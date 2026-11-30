/**
  ******************************************************************************
  * @file    ledbar.c
  * @brief   30-LED bar driver: six daisy-chained 74HC595s on SPI2 (STM32 LL),
  *          plus D4/D5/D6 indicator LEDs.
  *          Data goes out only when the image changes (LedBar_Commit);
  *          brightness comes from gating /OE and D4-D6 (LedBar_PwmTick).
  ******************************************************************************
  */
#include "ledbar.h"
#include "spi_util.h"

/* ---------------------------------------------------------------------------
 * LED -> chain bit map (verified against the PCB).
 *
 * Chain: MOSI -> U12 -> U15 -> U13 -> U16 -> U14 -> U17
 *   bit 0  = QA of U12 (first in chain), bit 7 = QH of U12,
 *   bit 8  = QA of U15 ... bit 47 = QH of U17.
 *
 * LED numbering: 0..9 = LEDB1 segment 1..10, 10..19 = LEDB2, 20..29 = LEDB3.
 * Each bar: segments 1-8 on QA-QH of one chip, 9-10 on QA-QB of the next.
 * ------------------------------------------------------------------------- */
static const uint8_t led_to_chain_bit[LEDBAR_NUM_LEDS] =
{
  /* LEDB1: U12, U15 */  0,  1,  2,  3,  4,  5,  6,  7,  8,  9,
  /* LEDB2: U13, U16 */ 16, 17, 18, 19, 20, 21, 22, 23, 24, 25,
  /* LEDB3: U14, U17 */ 32, 33, 34, 35, 36, 37, 38, 39, 40, 41,
};

/* Indicator LEDs: anode -> +3.3V, cathode -> 650R -> MCU pin (LOW = on). */
static GPIO_TypeDef * const ind_port[LEDBAR_NUM_BARS] =
{
  ControlD4_GPIO_Port, ControlD5_GPIO_Port, ControlD6_GPIO_Port
};
static const uint32_t ind_pin[LEDBAR_NUM_BARS] =
{
  ControlD4_Pin, ControlD5_Pin, ControlD6_Pin
};

#define LEDBAR_BAR_FIELD   0x3FFUL           /* 10 bits */
#define LEDBAR_ALL_MASK    0x3FFFFFFFUL      /* 30 bits */

/* Periodic resend of the latched frame, so a glitch on SCK/RCLK can't leave
 * wrong segments lit indefinitely. 0 = disabled. */
#ifndef LEDBAR_RESEND_MS
#define LEDBAR_RESEND_MS   250U
#endif

static uint32_t s_led_state;    /* bit n = LED n, 1 = on (RAM image, what modes draw) */
static uint32_t s_sent_state;   /* frame latched in the 595s; changes only when the image does */
static bool     s_sent_valid;   /* false = 595 contents unknown, next Commit must send */
static uint32_t s_t_last_send;  /* HAL_GetTick() of the last SPI send */

/* ---- Debug: watch these in the debugger ---------------------------------
 * ledbar_dbg_frame[k] : exact byte last shifted into chip k, AFTER
 *                       active-low inversion (0 bit = segment lit).
 *                       [0]=U12 LEDB1 seg1-8   [1]=U15 LEDB1 seg9-10 (bits 0-1)
 *                       [2]=U13 LEDB2 seg1-8   [3]=U16 LEDB2 seg9-10
 *                       [4]=U14 LEDB3 seg1-8   [5]=U17 LEDB3 seg9-10
 *                       bit 0 = QA = lowest segment of that chip.
 *                       Sent on the wire in order [5],[4],...,[0], MSB first.
 * ledbar_dbg_sends    : frames sent because the image changed
 * ledbar_dbg_resends  : periodic 250 ms refreshes of an unchanged frame
 * ledbar_dbg_fails    : SPI timeouts (frame not latched)
 * volatile so the optimiser keeps them; they cost 18 bytes of RAM. */
volatile uint8_t  ledbar_dbg_frame[LEDBAR_NUM_595];
volatile uint32_t ledbar_dbg_sends;
volatile uint32_t ledbar_dbg_resends;
volatile uint32_t ledbar_dbg_fails;
static uint8_t  s_ind_state;    /* bit b = indicator of bar b, 1 = on */
static uint8_t  s_pwm_phase;    /* 0 .. LEDBAR_PWM_PERIOD_TICKS-1 */

/* ===========================================================================
 * Low-level helpers
 * ========================================================================= */

/* ---------------------------------------------------------------------------
 * latch_pulse
 *   Pulses RCLK (PB4) high then low. The rising edge copies every 595's
 *   shift register to its output pins at the same instant, so the LEDs
 *   change only here, never while bits are being shifted in.
 *   Pulse is ~2 CPU cycles (~125 ns at 16 MHz), above the 595's minimum.
 * ------------------------------------------------------------------------- */
static void latch_pulse(void)
{
  LL_GPIO_SetOutputPin(LedBarRClk_GPIO_Port, LedBarRClk_Pin);
  LL_GPIO_ResetOutputPin(LedBarRClk_GPIO_Port, LedBarRClk_Pin);
}

/* ---------------------------------------------------------------------------
 * oe_write
 *   Drives /OE (PB9), shared by all six 595s.
 *   on: true = bar outputs driven (/OE LOW), false = all 30 bar LEDs dark
 *       (/OE HIGH), regardless of the latched data.
 * ------------------------------------------------------------------------- */
static void oe_write(bool on)
{
  if (on) { LL_GPIO_ResetOutputPin(OutEnableBars_GPIO_Port, OutEnableBars_Pin); }
  else    { LL_GPIO_SetOutputPin(OutEnableBars_GPIO_Port, OutEnableBars_Pin);   }
}

/* ---------------------------------------------------------------------------
 * indicator_write
 *   Immediately turns one indicator LED on or off by driving its GPIO.
 *   Does NOT touch s_ind_state.
 *   bar: 0 = D4 (PA7), 1 = D5 (PA8), 2 = D6 (PA9)
 *   on:  true = LED lit. LEDs are active-low, so "on" drives the pin LOW.
 * ------------------------------------------------------------------------- */
static void indicator_write(uint8_t bar, bool on)
{
  if (on) { LL_GPIO_ResetOutputPin(ind_port[bar], ind_pin[bar]); }
  else    { LL_GPIO_SetOutputPin(ind_port[bar], ind_pin[bar]);   }
}

/* ---------------------------------------------------------------------------
 * shift_out
 *   Converts a 30-bit LED image into the 48 bits the 595 chain needs and
 *   clocks them out over SPI2. The LEDs do NOT change yet - call
 *   latch_pulse() afterwards to make the new data visible.
 *
 *   Steps:
 *     1. LED number -> chain bit, via led_to_chain_bit[] -> frame[6]
 *        (frame[0] = U12 ... frame[5] = U17; bit 0 = QA ... bit 7 = QH)
 *     2. Invert every byte when LEDBAR_ACTIVE_LOW (lit LED = 0 bit)
 *     3. Send frame[5] first, frame[0] last, MSB first (48 SCK edges)
 *     4. Wait for SPI2 to go idle
 *
 *   leds:   bit n = LED n, 1 = on (only bits 0..29 are used)
 *   return: true = all 48 bits sent; false = SPI timeout (chain contents
 *           undefined, do not latch)
 * ------------------------------------------------------------------------- */
static bool shift_out(uint32_t leds)
{
  uint8_t frame[LEDBAR_NUM_595] = {0};

  for (uint8_t i = 0U; i < LEDBAR_NUM_LEDS; i++)
  {
    if (leds & (1UL << i))
    {
      uint8_t bit = led_to_chain_bit[i];
      frame[bit >> 3] |= (uint8_t)(1U << (bit & 7U));
    }
  }

#if LEDBAR_ACTIVE_LOW
  for (uint8_t k = 0U; k < LEDBAR_NUM_595; k++)
  {
    frame[k] = (uint8_t)~frame[k];   /* unused outputs end up HIGH = off */
  }
#endif

  for (uint8_t k = 0U; k < LEDBAR_NUM_595; k++)
  {
    ledbar_dbg_frame[k] = frame[k];  /* debugger copy of exactly what is sent */
  }

  /* The first byte shifted travels to the far end of the chain, so send the
   * last chip's byte first. MSB-first puts byte bit 7 on QH, bit 0 on QA. */
  for (int8_t k = (int8_t)LEDBAR_NUM_595 - 1; k >= 0; k--)
  {
    if (!SPI_Util_Xfer8(SPI2, frame[k], NULL))
    {
      SPI_Util_FlushRx(SPI2);
      return false;
    }
  }

  return SPI_Util_WaitIdle(SPI2);
}

/* ===========================================================================
 * Init
 * ========================================================================= */

/* ---------------------------------------------------------------------------
 * LedBar_Init
 *   One-time setup after MX_GPIO_Init/MX_SPI2_Init. Ends with every LED
 *   off and the 595s holding an all-off frame. /OE and D4-D6 stay off
 *   until LedBar_PwmTick() starts gating them.
 *     - D4-D6 off (CubeMX leaves those pins LOW = on)
 *     - bars blanked via /OE while the 595s are reset through /SRCLR
 *     - SPI2 enabled, an all-off frame shifted in and latched
 *   Called once from main() before the timer starts.
 * ------------------------------------------------------------------------- */
void LedBar_Init(void)
{
  for (uint8_t b = 0U; b < LEDBAR_NUM_BARS; b++) { indicator_write(b, false); }
  oe_write(false);

  SPI_Util_Prepare(SPI2);
  SPI_Util_FlushRx(SPI2);

  /* MX_GPIO_Init leaves /SRCLR low (registers held in clear). Latch the
   * cleared state, then release /SRCLR so data can shift in. */
  LL_GPIO_ResetOutputPin(ClearRegBars_GPIO_Port, ClearRegBars_Pin);
  latch_pulse();
  LL_GPIO_SetOutputPin(ClearRegBars_GPIO_Port, ClearRegBars_Pin);

  /* Cleared = all outputs LOW = all segments ON with active-low wiring,
   * so force a real all-off frame out. */
  s_led_state  = 0U;
  s_ind_state  = 0U;
  s_pwm_phase  = 0U;
  s_sent_valid = false;
  (void)LedBar_Commit();
}

/* ===========================================================================
 * Image setters - these only change the RAM image. Nothing reaches the bars
 * until LedBar_Commit(); indicators follow the image on the next PwmTick.
 * ========================================================================= */

/* LedBar_SetLed
 *   Sets one segment on/off, leaving all others unchanged.
 *   led: 0..29 (0-9 = LEDB1 seg 1-10, 10-19 = LEDB2, 20-29 = LEDB3);
 *        out-of-range values are ignored. */
void LedBar_SetLed(uint8_t led, bool on)
{
  if (led >= LEDBAR_NUM_LEDS) { return; }

  if (on) { s_led_state |=  (1UL << led); }
  else    { s_led_state &= ~(1UL << led); }
}

/* LedBar_SetBarMask
 *   Replaces all 10 segments of one bar with an exact on/off pattern;
 *   the other two bars are untouched.
 *   bar:  0..2 = LEDB1..LEDB3 (out of range is ignored)
 *   mask: bit 0 = segment 1 ... bit 9 = segment 10, 1 = on
 *         e.g. 0x001 = seg 1 only, 0x200 = seg 10 only, 0x3FF = all */
void LedBar_SetBarMask(uint8_t bar, uint16_t mask)
{
  if (bar >= LEDBAR_NUM_BARS) { return; }

  uint32_t shift = (uint32_t)bar * LEDBAR_LEDS_PER_BAR;
  uint32_t field = LEDBAR_BAR_FIELD << shift;
  s_led_state = (s_led_state & ~field) | (((uint32_t)mask & LEDBAR_BAR_FIELD) << shift);
}

/* LedBar_SetBarLevel
 *   Bar-graph fill: lights segments 1..level of one bar, the rest off.
 *   bar:   0..2 = LEDB1..LEDB3
 *   level: 0 = all off ... 10 = all on (values above 10 clamp to 10) */
void LedBar_SetBarLevel(uint8_t bar, uint8_t level)
{
  if (level > LEDBAR_LEDS_PER_BAR) { level = LEDBAR_LEDS_PER_BAR; }
  LedBar_SetBarMask(bar, (uint16_t)((1UL << level) - 1UL));
}

/* LedBar_SetAll
 *   Replaces all 30 segments at once (indicators untouched).
 *   mask: bit n = LED n, 1 = on; bits above 29 are ignored,
 *         so 0xFFFFFFFF means "everything on". */
void LedBar_SetAll(uint32_t mask)
{
  s_led_state = mask & LEDBAR_ALL_MASK;
}

/* LedBar_GetAll
 *   Returns the current 30-segment RAM image (bit n = LED n, 1 = on).
 *   This is what will be shown, not a readback from the hardware. */
uint32_t LedBar_GetAll(void)
{
  return s_led_state;
}

/* LedBar_SetIndicator
 *   Marks a bar's indicator LED on/off in the image. Shown from the next
 *   LedBar_PwmTick(), at the same duty as the bars.
 *   bar: 0 = D4 (LEDB1), 1 = D5 (LEDB2), 2 = D6 (LEDB3) */
void LedBar_SetIndicator(uint8_t bar, bool on)
{
  if (bar >= LEDBAR_NUM_BARS) { return; }

  if (on) { s_ind_state |=  (uint8_t)(1U << bar); }
  else    { s_ind_state &= (uint8_t)~(1U << bar); }
}

/* LedBar_Clear
 *   Turns everything off in the image: all 30 segments and D4-D6. */
void LedBar_Clear(void)
{
  s_led_state = 0U;
  s_ind_state = 0U;
}

/* ===========================================================================
 * Output
 * ========================================================================= */

/* ---------------------------------------------------------------------------
 * LedBar_Commit
 *   Keeps the 595s in step with the bar image:
 *     - image changed (or last send failed): send the new image, latch it,
 *       and make it the new s_sent_state
 *     - image unchanged: nothing, except every LEDBAR_RESEND_MS (250 ms) the
 *       already-latched frame (s_sent_state) is re-sent and re-latched, to
 *       wipe out any glitch. s_sent_state itself is NOT updated by a resend.
 *   Fine to call after every redraw: usually returns without SPI traffic.
 *   Indicators are not part of this: LedBar_PwmTick reads them directly.
 *   return: true = 595s match s_sent_state; false = SPI timeout, will
 *           retry on the next call
 *   Called by: App_Service after each redraw, and LedBar_Init.
 * ------------------------------------------------------------------------- */
bool LedBar_Commit(void)
{
  uint32_t now     = HAL_GetTick();
  uint32_t img     = s_led_state;
  bool     changed = !s_sent_valid || (img != s_sent_state);

  if (!changed)
  {
    if ((LEDBAR_RESEND_MS == 0U) || ((now - s_t_last_send) < LEDBAR_RESEND_MS))
    {
      return true;
    }
    img = s_sent_state;              /* refresh only: same frame, buffer untouched */
  }

  if (!shift_out(img))
  {
    s_sent_valid = false;            /* contents unknown: force a full send next call */
    ledbar_dbg_fails++;
    return false;
  }
  latch_pulse();
  s_t_last_send = now;

  if (changed)
  {
    s_sent_state = img;
    s_sent_valid = true;
    ledbar_dbg_sends++;
  }
  else
  {
    ledbar_dbg_resends++;
  }
  return true;
}

/* ---------------------------------------------------------------------------
 * LedBar_PwmTick
 *   Brightness control. Each call advances the PWM phase; for the first
 *   LEDBAR_PWM_ON_TICKS phases of every LEDBAR_PWM_PERIOD_TICKS:
 *     - /OE on  -> all 30 bar LEDs show the latched data
 *     - D4-D6 follow the image
 *   For the rest of the period /OE and D4-D6 are off.
 *   Only GPIO writes (a few us), no SPI.
 *   Called by: main loop, once per TIM1 update (~940 Hz) -> with 1 of 3:
 *   33% duty, ~313 Hz refresh.
 * ------------------------------------------------------------------------- */
void LedBar_PwmTick(void)
{
  bool on = (s_pwm_phase < LEDBAR_PWM_ON_TICKS);

  oe_write(on);
  for (uint8_t b = 0U; b < LEDBAR_NUM_BARS; b++)
  {
    indicator_write(b, on && ((s_ind_state & (1U << b)) != 0U));
  }

  s_pwm_phase = (uint8_t)((s_pwm_phase + 1U) % LEDBAR_PWM_PERIOD_TICKS);
}
