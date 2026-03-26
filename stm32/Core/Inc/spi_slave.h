/**
 * spi_slave.h — SPI DMA slave driver
 *
 * SPI1 in slave mode, NSS hardware (PA4 falling edge triggers transfer).
 * Both TX and RX use DMA for deterministic timing.
 *
 * CubeMX config:
 *   SPI1: Full-Duplex Slave, 8-bit, CPOL=0, CPHA=0, NSS=Hardware Input
 *   DMA:  SPI1_RX → DMA2 Stream0 Ch3  (Normal, Byte)
 *         SPI1_TX → DMA2 Stream3 Ch3  (Normal, Byte)
 *   NVIC: SPI1 global IRQ enabled, DMA complete IRQs enabled
 */

#pragma once
#include <stdint.h>
#include "packets.h"

/* Watchdog: if no SPI frame arrives within this many ms → stop motor.
 * 1000 ms is safe for first-run debugging; tighten to 200 in production. */
#define SPI_WATCHDOG_MS   1000u

void     SpiSlave_Init(void);
void     SpiSlave_ArmTransfer(void);           /* re-arm after each frame  */
uint8_t  SpiSlave_IsFrameReady(void);          /* poll from main loop      */
void     SpiSlave_GetCommand(CommandPacket_t *out);
void     SpiSlave_SetResponse(const ResponsePacket_t *rsp);
uint32_t SpiSlave_MsSinceLastFrame(void);      /* for watchdog check       */
