/**
  ******************************************************************************
  * @file    spi_util.h
  * @brief   Small blocking 8-bit SPI helpers for STM32G0 LL (full-duplex master).
  *          Header-only; shared by ledbar.c and mcp3208.c.
  ******************************************************************************
  */
#ifndef SPI_UTIL_H
#define SPI_UTIL_H

#include "main.h"
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/* Busy-wait guard. At 16 MHz this is a few ms, far longer than one byte
 * at any prescaler, so it only trips if the SPI is disabled or wedged. */
#ifndef SPI_UTIL_SPIN_LIMIT
#define SPI_UTIL_SPIN_LIMIT  10000UL
#endif

/* CubeMX's LL init does not set FRXTH or enable the peripheral.
 * FRXTH = quarter makes RXNE fire on every 8-bit frame. */
static inline void SPI_Util_Prepare(SPI_TypeDef *spi)
{
  LL_SPI_SetRxFIFOThreshold(spi, LL_SPI_RX_FIFO_TH_QUARTER);
  LL_SPI_Enable(spi);
}

/* Discard anything left in the RX FIFO and clear a pending overrun. */
static inline void SPI_Util_FlushRx(SPI_TypeDef *spi)
{
  while (LL_SPI_IsActiveFlag_RXNE(spi))
  {
    (void)LL_SPI_ReceiveData8(spi);
  }
  LL_SPI_ClearFlag_OVR(spi);
}

/* Send one byte and read the byte clocked in at the same time.
 * rx may be NULL (write-only use, e.g. shift registers with no MISO). */
static inline bool SPI_Util_Xfer8(SPI_TypeDef *spi, uint8_t tx, uint8_t *rx)
{
  uint32_t n = SPI_UTIL_SPIN_LIMIT;
  while (!LL_SPI_IsActiveFlag_TXE(spi))
  {
    if (--n == 0U) { return false; }
  }
  LL_SPI_TransmitData8(spi, tx);

  n = SPI_UTIL_SPIN_LIMIT;
  while (!LL_SPI_IsActiveFlag_RXNE(spi))
  {
    if (--n == 0U) { return false; }
  }
  uint8_t r = LL_SPI_ReceiveData8(spi);   /* always read: keeps RX FIFO from overrunning */
  if (rx != NULL) { *rx = r; }
  return true;
}

/* Wait until the last frame has fully left the shift register. */
static inline bool SPI_Util_WaitIdle(SPI_TypeDef *spi)
{
  uint32_t n = SPI_UTIL_SPIN_LIMIT;
  while (LL_SPI_IsActiveFlag_BSY(spi))
  {
    if (--n == 0U) { return false; }
  }
  return true;
}

#endif /* SPI_UTIL_H */
