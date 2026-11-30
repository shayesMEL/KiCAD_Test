/**
  ******************************************************************************
  * @file    ledbar.h
  * @brief   3 x 10-segment LED bars (30 LEDs) on a chain of six 74HC595s, SPI2,
  *          plus one indicator LED per bar (D4 -> LEDB1, D5 -> LEDB2, D6 -> LEDB3).
  *
  *          SPI2 MOSI -> SER, SPI2 SCK -> SRCLK
  *          LedBarRClk    -> RCLK   (latch)
  *          OutEnableBars -> /OE    (active low, PWMed for brightness)
  *          ClearRegBars  -> /SRCLR (active low)
  *          ControlD4/5/6 -> D4/D5/D6 cathodes (active low)
  *
  *  How it works
  *    1. Set* functions edit a RAM image only.
  *    2. LedBar_Commit() sends the image to the 595s over SPI and latches it,
  *       but ONLY if it differs from what was last sent. Call it after
  *       drawing; calling it every frame costs nothing when nothing changed.
  *    3. LedBar_PwmTick() sets brightness by gating /OE (all 30 bar LEDs at
  *       once) and D4-D6 together: on for LEDBAR_PWM_ON_TICKS out of every
  *       LEDBAR_PWM_PERIOD_TICKS ticks. No SPI traffic, just GPIO writes.
  *       Call at a fixed rate; refresh = tick rate / LEDBAR_PWM_PERIOD_TICKS,
  *       which must stay above LEDBAR_PWM_MIN_REFRESH_HZ.
  ******************************************************************************
  */
#ifndef LEDBAR_H
#define LEDBAR_H

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

#define LEDBAR_NUM_BARS       3U
#define LEDBAR_LEDS_PER_BAR   10U
#define LEDBAR_NUM_LEDS       (LEDBAR_NUM_BARS * LEDBAR_LEDS_PER_BAR)   /* 30 */
#define LEDBAR_NUM_595        6U                                       /* 48 chain bits */

/* Brightness: on for ON_TICKS out of every PERIOD_TICKS PwmTick calls.
 * With TIM1 at ~940 Hz: 1 of 3 -> 33% duty, ~313 Hz refresh. */
#ifndef LEDBAR_PWM_PERIOD_TICKS
#define LEDBAR_PWM_PERIOD_TICKS     3U
#endif
#ifndef LEDBAR_PWM_ON_TICKS
#define LEDBAR_PWM_ON_TICKS         1U
#endif
#define LEDBAR_PWM_MIN_REFRESH_HZ   120U

/* Board wiring: bar anodes -> 1.2k -> +3.3V, cathodes -> 595 outputs,
 * so a LOW output turns the segment on.
 * 0: 595 output HIGH = segment on (595 sources current through the LED).
 * 1: 595 output LOW  = segment on (595 sinks current).                  */
#ifndef LEDBAR_ACTIVE_LOW
#define LEDBAR_ACTIVE_LOW     1
#endif

void     LedBar_Init(void);

/* Image editing (RAM only) */
void     LedBar_SetLed(uint8_t led, bool on);            /* led 0..29 */
void     LedBar_SetBarMask(uint8_t bar, uint16_t mask);  /* bar 0..2, mask bits 0..9 */
void     LedBar_SetBarLevel(uint8_t bar, uint8_t level); /* bar-graph fill, 0..10 */
void     LedBar_SetAll(uint32_t mask);                   /* bit n = LED n */
uint32_t LedBar_GetAll(void);
void     LedBar_SetIndicator(uint8_t bar, bool on);      /* bar 0..2 -> D4..D6 */
void     LedBar_Clear(void);                             /* segments + indicators */

/* Output */
bool     LedBar_Commit(void);                            /* send if changed */
void     LedBar_PwmTick(void);                           /* brightness gating */

#endif /* LEDBAR_H */
