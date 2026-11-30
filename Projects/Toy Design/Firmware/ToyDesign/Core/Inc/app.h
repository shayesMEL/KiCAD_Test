/**
  ******************************************************************************
  * @file    app.h
  * @brief   Application layer: startup animation, then the run loop
  *          (poll MCP3208 + buttons -> detect mode -> mode drives LEDs).
  *
  *          main.c calls, all from the main loop (nothing here runs in an ISR):
  *            App_Init()             once, after peripheral init
  *            App_SampleTick()       once per TIM1 update (after LedBar_PwmTick)
  *            App_Service(now_ms)    every main-loop pass
  ******************************************************************************
  */
#ifndef APP_H
#define APP_H

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

void App_Init(void);
void App_SampleTick(void);
void App_Service(uint32_t now_ms);

#endif /* APP_H */
