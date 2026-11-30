/**
  ******************************************************************************
  * @file    mcp3208.c
  * @brief   MCP3208 driver, 3 x 8-bit SPI frames per conversion.
  *
  *  TX byte 0: 0 0 0 0 0 START SGL/DIFF D2
  *  TX byte 1: D1 D0 x x x x x x
  *  TX byte 2: x (don't care)
  *  RX byte 1: ? ? ? NULL B11 B10 B9 B8
  *  RX byte 2: B7 .. B0
  ******************************************************************************
  */
#include "mcp3208.h"
#include "spi_util.h"
#include <string.h>

static inline void cs_low(const MCP3208_t *dev)
{
  LL_GPIO_ResetOutputPin(dev->cs_port, dev->cs_pin);
}

/* tCSH (CS high between conversions) is 500 ns min. Pad a little so
 * back-to-back calls in ReadAll can't violate it. */
static inline void cs_high(const MCP3208_t *dev)
{
  LL_GPIO_SetOutputPin(dev->cs_port, dev->cs_pin);
  for (volatile uint8_t i = 0U; i < 4U; i++) { }
}

/* Actual SCK from the SPI prescaler and the APB clock that feeds it. */
static uint32_t spi_sck_hz(SPI_TypeDef *spi)
{
  LL_RCC_ClocksTypeDef clk;
  LL_RCC_GetSystemClocksFreq(&clk);

  uint32_t br = (LL_SPI_GetBaudRatePrescaler(spi) & SPI_CR1_BR) >> SPI_CR1_BR_Pos;
  return clk.PCLK1_Frequency >> (br + 1U);    /* fPCLK / 2^(BR+1) */
}

MCP3208_Status MCP3208_Init(MCP3208_t *dev, SPI_TypeDef *spi,
                            GPIO_TypeDef *cs_port, uint32_t cs_pin,
                            uint16_t vref_mV)
{
  if ((dev == NULL) || (spi == NULL) || (cs_port == NULL) || (vref_mV == 0U))
  {
    return MCP3208_ERR_PARAM;
  }

  dev->spi     = spi;
  dev->cs_port = cs_port;
  dev->cs_pin  = cs_pin;
  dev->vref_mV = vref_mV;
  memset(dev->last_raw, 0, sizeof(dev->last_raw));

  cs_high(dev);   /* deselect before the SPI starts driving SCK */

  if (spi_sck_hz(spi) > MCP3208_MAX_SCK_HZ)
  {
    return MCP3208_ERR_CLOCK;
  }

  SPI_Util_Prepare(spi);
  SPI_Util_FlushRx(spi);
  return MCP3208_OK;
}

MCP3208_Status MCP3208_Read(MCP3208_t *dev, uint8_t channel,
                            MCP3208_Mode mode, uint16_t *raw)
{
  if ((dev == NULL) || (raw == NULL) || (channel >= MCP3208_NUM_CHANNELS))
  {
    return MCP3208_ERR_PARAM;
  }

  uint8_t tx0 = (uint8_t)(0x04U | ((uint8_t)mode << 1) | (channel >> 2));
  uint8_t tx1 = (uint8_t)((channel & 0x03U) << 6);
  uint8_t rx1 = 0U;
  uint8_t rx2 = 0U;

  cs_low(dev);
  bool ok = SPI_Util_Xfer8(dev->spi, tx0, NULL)
         && SPI_Util_Xfer8(dev->spi, tx1, &rx1)
         && SPI_Util_Xfer8(dev->spi, 0x00U, &rx2)
         && SPI_Util_WaitIdle(dev->spi);
  cs_high(dev);

  if (!ok)
  {
    SPI_Util_FlushRx(dev->spi);
    return MCP3208_ERR_TIMEOUT;
  }

  *raw = (uint16_t)(((uint16_t)(rx1 & 0x0FU) << 8) | rx2);
  return MCP3208_OK;
}

MCP3208_Status MCP3208_ReadAll(MCP3208_t *dev)
{
  if (dev == NULL) { return MCP3208_ERR_PARAM; }

  for (uint8_t ch = 0U; ch < MCP3208_NUM_CHANNELS; ch++)
  {
    MCP3208_Status st = MCP3208_Read(dev, ch, MCP3208_SINGLE, &dev->last_raw[ch]);
    if (st != MCP3208_OK) { return st; }
  }
  return MCP3208_OK;
}

uint32_t MCP3208_RawToMillivolts(const MCP3208_t *dev, uint16_t raw)
{
  return (((uint32_t)raw * dev->vref_mV) + (MCP3208_FULL_SCALE / 2U)) / MCP3208_FULL_SCALE;
}
