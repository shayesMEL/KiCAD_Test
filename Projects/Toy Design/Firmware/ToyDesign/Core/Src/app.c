/**
  ******************************************************************************
  * @file    app.c
  * @brief   Application layer.
  *
  *  Flow:   APP_STARTUP (startup routine, runs once) -> APP_RUN (analog mode)
  *
  *  Startup routine:
  *    D4+D5+D6 flash once -> one segment chases 1..10 on all three bars
  *    together, once -> analog mode.
  *
  *  APP_RUN, every APP_FRAME_MS:
  *    1. Inputs   - latest filtered ADC values + debounced button events
  *    2. Detect   - Mode_Detect() picks the active mode
  *    3. Update   - LED image is cleared, the mode's update() redraws it
  *    4. Overlay  - after a mode change, D4-D6 show the mode number briefly
  *                  (only when there is more than one mode)
  *    5. Commit   - bar data goes out over SPI only if the image changed
  *
  *  ADC sampling is spread out: one MCP3208 channel per TIM1 tick (~60 us of
  *  SPI1 traffic), so the main loop never stalls long enough to disturb the
  *  LED brightness PWM (LedBar_PwmTick).
  *
  *  ---- Adding a mode ----------------------------------------------------
  *    1. Add an entry to AppMode (before APP_MODE_COUNT).
  *    2. Write  static void mode_xxx_update(const AppInputs *in, uint32_t now)
  *       (optional enter() for one-time setup when the mode is selected).
  *    3. Add it to mode_table[] in the same order as AppMode.
  *    4. If it should be entered some other way than left/right, extend Mode_Detect().
  *  A mode only has to set what it wants lit: the image is cleared before
  *  every update() call. Use LedBar_SetBarLevel/SetBarMask/SetLed and
  *  LedBar_SetIndicator. Never block inside update().
  ******************************************************************************
  */
#include "app.h"
#include "ledbar.h"
#include "mcp3208.h"

/* ========================================================================= */
/* Configuration                                                             */
/* ========================================================================= */

/* 1: play the startup routine once at power-up. 0: go straight to APP_RUN. */
#ifndef APP_RUN_STARTUP_ANIM
#define APP_RUN_STARTUP_ANIM   1
#endif

#define APP_FRAME_MS           10U    /* run-loop update rate: 100 Hz */
#define APP_DEBOUNCE_MS        20U
#define APP_MODE_SHOW_MS       800U   /* D4-D6 show the mode number after a change */

/* Startup routine timing. */
#define ANIM_FLASH_ON_MS       300U   /* D4+D5+D6 on */
#define ANIM_FLASH_OFF_MS      150U   /* gap before the bar chase */
#define ANIM_STEP_MS           100U   /* per bar segment (10 steps = 1 s) */

/* MCP3208 (U11): VREF tied to +5V. Channel map from the PCB. */
#define ADC_VREF_MV            5000U
#define ADC_CH_MLX_OUT1        0U     /* U4 MLX90333 position sensor OUT1 */
#define ADC_CH_MLX_OUT2        1U     /* U4 MLX90333 position sensor OUT2 */
#define ADC_CH_ANGLE_1         2U     /* U5 A1330 */
#define ADC_CH_ANGLE_2         3U     /* U6 A1330 */
#define ADC_CH_ANGLE_3         4U     /* U8 A1330 */
#define ADC_NUM_USED           5U     /* CH0..CH4; CH5-7 unconnected */

#define ADC_MAX                (MCP3208_FULL_SCALE - 1U)   /* 4095 */
#define LEVEL_HYST_COUNTS      40U    /* ~1% FS dead band around each bar step */

/* ========================================================================= */
/* Types                                                                     */
/* ========================================================================= */

typedef enum
{
  APP_MODE_ANALOG = 0,        /* LEDB1-3 = A1330 U5/U6/U8 bar graphs, D5 = "in between" */
  APP_MODE_COUNT
} AppMode;

typedef struct
{
  uint16_t adc[ADC_NUM_USED];   /* filtered, 0..4095, index = MCP3208 channel */
  bool     left_down;           /* debounced level, true = held */
  bool     right_down;
  bool     left_pressed;        /* press event, true for one frame */
  bool     right_pressed;
} AppInputs;

typedef struct
{
  void (*enter)(void);                                 /* may be NULL */
  void (*update)(const AppInputs *in, uint32_t now_ms);
} ModeDesc;

typedef struct
{
  GPIO_TypeDef *port;
  uint32_t      pin;
  bool          raw_last;
  bool          stable;         /* true = pressed */
  uint32_t      t_change;
} Button;

typedef enum { APP_STARTUP, APP_RUN } AppState;

/* ========================================================================= */
/* State                                                                     */
/* ========================================================================= */

static AppState  s_state;
static AppMode   s_mode;
static AppInputs s_in;
static uint32_t  s_t_frame;
static uint32_t  s_t_mode_changed;

static MCP3208_t s_adc;
static uint32_t  s_adc_acc[ADC_NUM_USED];   /* IIR accumulators, 4x scaled */
static bool      s_adc_primed[ADC_NUM_USED];
static uint8_t   s_adc_next_ch;
static uint32_t  s_adc_errors;              /* watch in the debugger */

/* Left button SW1 = ReadLeft1 (PB1), right button SW2 = ReadRight2 (PB0).
 * Pressed pulls the pin LOW (100k pull-ups). */
static Button s_left  = { ReadLeft1_GPIO_Port,  ReadLeft1_Pin,  false, false, 0U };
static Button s_right = { ReadRight2_GPIO_Port, ReadRight2_Pin, false, false, 0U };

/* ========================================================================= */
/* Inputs                                                                    */
/* ========================================================================= */

/* ---------------------------------------------------------------------------
 * App_SampleTick
 *   Reads ONE MCP3208 channel and stores a smoothed value in s_in.adc[ch],
 *   then moves on to the next channel (CH0 -> CH1 -> ... -> CH4 -> CH0).
 *   Spreading the reads out keeps each call short (~60 us) so the LED
 *   brightness PWM never gets delayed.
 *   Smoothing: running average, each new reading has 1/4 weight
 *   (the first reading of a channel is taken as-is).
 *   On an SPI error the old value is kept and s_adc_errors is incremented.
 *   Called by: main loop, once per TIM1 update (~940 Hz), so each channel
 *   updates at ~188 Hz.
 * ------------------------------------------------------------------------- */
void App_SampleTick(void)
{
  uint8_t  ch = s_adc_next_ch;
  uint16_t raw;

  if (MCP3208_Read(&s_adc, ch, MCP3208_SINGLE, &raw) == MCP3208_OK)
  {
    /* First-order IIR, alpha = 1/4. acc holds 4x the filtered value. */
    if (!s_adc_primed[ch])
    {
      s_adc_acc[ch]    = (uint32_t)raw * 4U;
      s_adc_primed[ch] = true;
    }
    else
    {
      s_adc_acc[ch] = s_adc_acc[ch] - (s_adc_acc[ch] / 4U) + raw;
    }
    s_in.adc[ch] = (uint16_t)(s_adc_acc[ch] / 4U);
  }
  else
  {
    s_adc_errors++;   /* keep the last good value */
  }

  s_adc_next_ch = (uint8_t)((ch + 1U) % ADC_NUM_USED);
}

/* ---------------------------------------------------------------------------
 * button_poll
 *   Reads one button pin and debounces it. A new state is accepted only
 *   after the pin has held the same level for APP_DEBOUNCE_MS (20 ms).
 *   Updates b->stable (true = held down).
 *   b:      button to check (s_left or s_right)
 *   now:    current time in ms (HAL_GetTick)
 *   return: true exactly once per press, on the frame the press is
 *           accepted; false otherwise (including on release)
 *   Note: pins are active-low (pressed = 0 V), hence the "!" on the read.
 * ------------------------------------------------------------------------- */
static bool button_poll(Button *b, uint32_t now)
{
  bool raw = !LL_GPIO_IsInputPinSet(b->port, b->pin);

  if (raw != b->raw_last)
  {
    b->raw_last = raw;
    b->t_change = now;
  }
  else if ((raw != b->stable) && ((now - b->t_change) >= APP_DEBOUNCE_MS))
  {
    b->stable = raw;
    return raw;
  }
  return false;
}

/* ---------------------------------------------------------------------------
 * inputs_update
 *   Refreshes the button fields of s_in for this frame:
 *     left/right_pressed - true for one frame when a press is accepted
 *     left/right_down    - true while the button is held
 *   ADC fields are not touched here (App_SampleTick keeps them current).
 *   Called by: App_Service, once per frame (every 10 ms).
 * ------------------------------------------------------------------------- */
static void inputs_update(uint32_t now)
{
  s_in.left_pressed  = button_poll(&s_left,  now);
  s_in.right_pressed = button_poll(&s_right, now);
  s_in.left_down     = s_left.stable;
  s_in.right_down    = s_right.stable;
  /* s_in.adc[] is kept current by App_SampleTick(). */
}

/* ========================================================================= */
/* Helpers for modes                                                         */
/* ========================================================================= */

/* ---------------------------------------------------------------------------
 * adc_to_level
 *   Converts an ADC reading to a bar-graph level, with a dead band so a
 *   reading sitting right on a step boundary doesn't flicker between two
 *   levels.
 *   raw:    ADC count, 0..4095 (0 V .. 5 V)
 *   prev:   level returned last time for this bar (0..10)
 *   return: new level 0..10. Stays at prev until raw moves more than
 *           LEVEL_HYST_COUNTS (~1% of full scale) past the boundary.
 *   Mapping is linear over the full 0-5 V range (not yet calibrated to
 *   the A1330's real output swing).
 * ------------------------------------------------------------------------- */
static uint8_t adc_to_level(uint16_t raw, uint8_t prev)
{
  uint8_t cand = (uint8_t)(((uint32_t)raw * LEDBAR_LEDS_PER_BAR + (ADC_MAX / 2U)) / ADC_MAX);
  if (cand == prev) { return prev; }

  int32_t center = (int32_t)(((uint32_t)prev * ADC_MAX) / LEDBAR_LEDS_PER_BAR);
  int32_t dist   = (int32_t)raw - center;
  if (dist < 0) { dist = -dist; }

  int32_t keep = (int32_t)(ADC_MAX / (2U * LEDBAR_LEDS_PER_BAR)) + (int32_t)LEVEL_HYST_COUNTS;
  return (dist < keep) ? prev : cand;
}

/* ---------------------------------------------------------------------------
 * is_between
 *   True if v lies between a and b, inclusive, in either order
 *   (a <= v <= b or b <= v <= a). Equal values count as "between".
 * ------------------------------------------------------------------------- */
static bool is_between(uint8_t v, uint8_t a, uint8_t b)
{
  uint8_t lo = (a < b) ? a : b;
  uint8_t hi = (a < b) ? b : a;
  return (v >= lo) && (v <= hi);
}

/* ========================================================================= */
/* Modes                                                                     */
/* ========================================================================= */

/* Every mode has:
 *   update(in, now) - REQUIRED. Called every frame (10 ms) with the LED
 *                     image already cleared; set whatever should be lit.
 *   enter()         - optional. Called once when the mode is selected,
 *                     to reset the mode's own state. */

/* --- APP_MODE_ANALOG: each A1330 angle sensor drives one bar ----------------- */
static uint8_t s_bar_level[LEDBAR_NUM_BARS];   /* last level per bar, for hysteresis */

/* mode_analog_enter: resets the remembered bar levels to 0. */
static void mode_analog_enter(void)
{
  for (uint8_t b = 0U; b < LEDBAR_NUM_BARS; b++) { s_bar_level[b] = 0U; }
}

/* ---------------------------------------------------------------------------
 * mode_analog_update
 *   Bars: bar graph per sensor - LEDB1 = U5 (CH2), LEDB2 = U6 (CH3),
 *         LEDB3 = U8 (CH4). Higher voltage = more segments lit.
 *   D5 (green, LEDB2's indicator): on only when LEDB2's level is between
 *         LEDB1's and LEDB3's levels (inclusive). Compared on the displayed
 *         levels, so it agrees with what the bars show.
 *   D4, D6: off.
 * ------------------------------------------------------------------------- */
static void mode_analog_update(const AppInputs *in, uint32_t now_ms)
{
  (void)now_ms;
  static const uint8_t bar_ch[LEDBAR_NUM_BARS] =
  {
    ADC_CH_ANGLE_1, ADC_CH_ANGLE_2, ADC_CH_ANGLE_3   /* LEDB1, LEDB2, LEDB3 */
  };

  for (uint8_t b = 0U; b < LEDBAR_NUM_BARS; b++)
  {
    s_bar_level[b] = adc_to_level(in->adc[bar_ch[b]], s_bar_level[b]);
    LedBar_SetBarLevel(b, s_bar_level[b]);
  }

  LedBar_SetIndicator(1U, is_between(s_bar_level[1], s_bar_level[0], s_bar_level[2]));
}

/* Mode lookup table: AppMode -> its enter/update functions.
 * Order must match AppMode. */
static const ModeDesc mode_table[APP_MODE_COUNT] =
{
  [APP_MODE_ANALOG] = { mode_analog_enter, mode_analog_update },
};

/* ========================================================================= */
/* Mode detection                                                            */
/* ========================================================================= */

/* ---------------------------------------------------------------------------
 * Mode_Detect
 *   Decides which mode should be active this frame. It only RETURNS the
 *   mode; App_Service does the actual switch (via mode_set).
 *   Current rules:
 *     right press -> next mode, left press -> previous mode (both wrap).
 *     Each button acts on its own press event; the other button's state is
 *     not checked, so a stuck/shorted button can't block the working one.
 *     With only one mode these always return APP_MODE_ANALOG.
 *   current: mode active right now
 *   in:      this frame's inputs
 *   return:  mode to use (== current when nothing changes)
 *   Extend here for other detection, e.g. both buttons held, a magnet
 *   position on an A1330 or the MLX90333, or a long-press.
 *   If a mode needs the buttons for itself, gate these on the current mode.
 * ------------------------------------------------------------------------- */
static AppMode Mode_Detect(AppMode current, const AppInputs *in)
{
  if (in->right_pressed)
  {
    return (AppMode)((current + 1U) % APP_MODE_COUNT);
  }
  if (in->left_pressed)
  {
    return (AppMode)((current + APP_MODE_COUNT - 1U) % APP_MODE_COUNT);
  }
  return current;
}

/* ---------------------------------------------------------------------------
 * mode_set
 *   Switches to mode m: records it as active, starts the 0.8 s mode-number
 *   display on D4-D6 (multi-mode builds only), and calls the mode's
 *   enter() if it has one.
 * ------------------------------------------------------------------------- */
static void mode_set(AppMode m, uint32_t now)
{
  s_mode = m;
  s_t_mode_changed = now;
  if (mode_table[m].enter != NULL) { mode_table[m].enter(); }
}

/* ---------------------------------------------------------------------------
 * overlay_mode_number
 *   Overwrites D4-D6 in the image to show the mode number (1-based) in
 *   binary: D4 = bit 0, D5 = bit 1, D6 = bit 2.
 *     mode 1 = D4, mode 2 = D5, mode 3 = D4+D5, mode 4 = D6, ...
 *   Bars are left as the mode drew them.
 *   Called by: App_Service, after the mode's update(), for APP_MODE_SHOW_MS
 *   after a mode change - and only when APP_MODE_COUNT > 1, so it never fights
 *   analog mode's use of D5 while that is the only mode.
 * ------------------------------------------------------------------------- */
static void overlay_mode_number(AppMode m)
{
  uint8_t n = (uint8_t)(m + 1U);
  for (uint8_t b = 0U; b < LEDBAR_NUM_BARS; b++)
  {
    LedBar_SetIndicator(b, (n & (1U << b)) != 0U);
  }
}

/* ========================================================================= */
/* Startup routine (runs once)                                               */
/*   D4+D5+D6 flash -> gap -> segment 1..10 chase on all bars together       */
/* ========================================================================= */

typedef enum { ANIM_FLASH_ON, ANIM_FLASH_OFF, ANIM_CHASE } AnimPhase;

static AnimPhase anim_phase;   /* what the current step is doing */
static uint8_t   anim_seg;     /* lit segment during ANIM_CHASE, 0..9 */
static uint32_t  anim_t0;      /* start time of the current step, ms */

/* anim_apply
 *   Redraws the LED image for the current step:
 *     ANIM_FLASH_ON  -> D4, D5, D6 lit, bars off
 *     ANIM_FLASH_OFF -> everything off
 *     ANIM_CHASE     -> segment anim_seg lit on all three bars */
static void anim_apply(void)
{
  LedBar_Clear();
  if (anim_phase == ANIM_FLASH_ON)
  {
    for (uint8_t b = 0U; b < LEDBAR_NUM_BARS; b++) { LedBar_SetIndicator(b, true); }
  }
  else if (anim_phase == ANIM_CHASE)
  {
    for (uint8_t b = 0U; b < LEDBAR_NUM_BARS; b++)
    {
      LedBar_SetBarMask(b, (uint16_t)(1U << anim_seg));
    }
  }
}

#if APP_RUN_STARTUP_ANIM
/* anim_start: begins the routine at the D4-D6 flash and draws it. */
static void anim_start(uint32_t now)
{
  anim_phase = ANIM_FLASH_ON;
  anim_seg   = 0U;
  anim_t0    = now;
  anim_apply();
}
#endif

/* ---------------------------------------------------------------------------
 * anim_service
 *   Advances the routine when the current step's time is up, then redraws:
 *   flash on (300 ms) -> flash off (150 ms) -> 10 chase steps (100 ms each).
 *   now:    current time in ms
 *   return: true once segment 10 has been shown (routine done),
 *           false while still running
 *   Called by: App_Service every main-loop pass while in APP_STARTUP.
 * ------------------------------------------------------------------------- */
static bool anim_service(uint32_t now)
{
  uint32_t duration = (anim_phase == ANIM_FLASH_ON)  ? ANIM_FLASH_ON_MS  :
                      (anim_phase == ANIM_FLASH_OFF) ? ANIM_FLASH_OFF_MS :
                                                       ANIM_STEP_MS;
  if ((now - anim_t0) < duration) { return false; }
  anim_t0 += duration;

  switch (anim_phase)
  {
    case ANIM_FLASH_ON:
      anim_phase = ANIM_FLASH_OFF;
      break;

    case ANIM_FLASH_OFF:
      anim_phase = ANIM_CHASE;
      anim_seg   = 0U;
      break;

    case ANIM_CHASE:
    default:
      if (++anim_seg >= LEDBAR_LEDS_PER_BAR) { return true; }
      break;
  }
  anim_apply();
  return false;
}

/* ========================================================================= */
/* Public                                                                    */
/* ========================================================================= */

/* ---------------------------------------------------------------------------
 * App_Init
 *   One-time app setup: starts the MCP3208 on SPI1 (calls Error_Handler
 *   if that fails), then either starts the startup routine or goes
 *   straight to analog mode (APP_RUN_STARTUP_ANIM).
 *   Called once from main(), after LedBar_Init() and the timer start.
 * ------------------------------------------------------------------------- */
void App_Init(void)
{
  if (MCP3208_Init(&s_adc, SPI1, AdcCs_GPIO_Port, AdcCs_Pin, ADC_VREF_MV) != MCP3208_OK)
  {
    Error_Handler();
  }

  uint32_t now = HAL_GetTick();
  s_t_frame = now;
  s_mode    = APP_MODE_ANALOG;

#if APP_RUN_STARTUP_ANIM
  s_state = APP_STARTUP;
  anim_start(now);
#else
  s_state = APP_RUN;
  mode_set(APP_MODE_ANALOG, now);
#endif
}

/* ---------------------------------------------------------------------------
 * App_Service
 *   The app's main loop body. Safe to call as often as you like: it does
 *   real work only when it's due.
 *     APP_STARTUP: steps the startup routine; enters analog mode when it
 *                  finishes.
 *     APP_RUN, every APP_FRAME_MS (10 ms):
 *       1. inputs_update   - buttons (ADC is already current)
 *       2. Mode_Detect     - pick the mode, switch if it changed
 *       3. LedBar_Clear + the mode's update() - redraw the LED image
 *       4. overlay_mode_number - 0.8 s after a mode change (multi-mode only)
 *       5. LedBar_Commit   - send to the bars, only if the image changed
 *   Steady or slow-changing displays therefore cause little SPI traffic.
 *   now: current time in ms (HAL_GetTick)
 *   Called by: main loop, every pass.
 * ------------------------------------------------------------------------- */
void App_Service(uint32_t now)
{
  if (s_state == APP_STARTUP)
  {
    if (anim_service(now))
    {
      s_state   = APP_RUN;
      s_t_frame = now;
      mode_set(APP_MODE_ANALOG, now);
    }
    (void)LedBar_Commit();
    return;
  }

  if ((now - s_t_frame) < APP_FRAME_MS) { return; }
  s_t_frame += APP_FRAME_MS;

  inputs_update(now);

  AppMode next = Mode_Detect(s_mode, &s_in);
  if (next != s_mode) { mode_set(next, now); }

  LedBar_Clear();
  mode_table[s_mode].update(&s_in, now);

  if ((APP_MODE_COUNT > 1U) && ((now - s_t_mode_changed) < APP_MODE_SHOW_MS))
  {
    overlay_mode_number(s_mode);
  }

  (void)LedBar_Commit();   /* no-op unless the bar image changed */
}
