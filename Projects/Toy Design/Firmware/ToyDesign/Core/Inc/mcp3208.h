/**
  ******************************************************************************
  * @file    mcp3208.h
  * @brief   MCP3208 8-channel 12-bit SPI ADC driver (STM32 LL, SPI mode 0,0).
  *          CS is a plain GPIO output, not SPI hardware NSS.
  ******************************************************************************
  */
#ifndef MCP3208_H
#define MCP3208_H

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

#define MCP3208_NUM_CHANNELS   8U
#define MCP3208_FULL_SCALE     4096U

/* Datasheet max fCLK: 2 MHz at VDD = 5 V (1 MHz at 2.7 V). */
#ifndef MCP3208_MAX_SCK_HZ
#define MCP3208_MAX_SCK_HZ     2000000UL
#endif

typedef enum
{
  MCP3208_OK = 0,
  MCP3208_ERR_PARAM,
  MCP3208_ERR_CLOCK,     /* SPI SCK above MCP3208_MAX_SCK_HZ */
  MCP3208_ERR_TIMEOUT
} MCP3208_Status;

typedef enum
{
  MCP3208_DIFF   = 0,    /* channel 0..7 selects the pair per datasheet Table 5-2 */
  MCP3208_SINGLE = 1     /* channel 0..7 = CH0..CH7 vs AGND */
} MCP3208_Mode;

typedef struct
{
  SPI_TypeDef  *spi;                          /* e.g. SPI1 */
  GPIO_TypeDef *cs_port;                      /* chip-select GPIO port */
  uint32_t      cs_pin;                       /* LL_GPIO_PIN_x */
  uint16_t      vref_mV;                      /* voltage on the VREF pin */
  uint16_t      last_raw[MCP3208_NUM_CHANNELS]; /* filled by MCP3208_ReadAll */
} MCP3208_t;

MCP3208_Status MCP3208_Init(MCP3208_t *dev, SPI_TypeDef *spi,
                            GPIO_TypeDef *cs_port, uint32_t cs_pin,
                            uint16_t vref_mV);

MCP3208_Status MCP3208_Read(MCP3208_t *dev, uint8_t channel,
                            MCP3208_Mode mode, uint16_t *raw);

MCP3208_Status MCP3208_ReadAll(MCP3208_t *dev);   /* single-ended CH0..CH7 */

uint32_t       MCP3208_RawToMillivolts(const MCP3208_t *dev, uint16_t raw);

#endif /* MCP3208_H */
