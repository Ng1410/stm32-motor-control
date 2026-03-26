/**
 * uart_comm.h — USART2 interrupt-driven comm driver
 *
 * Wiring:
 *   PA2  USART2_TX (AF7) → Jetson pin 10 (RX)
 *   PA3  USART2_RX (AF7) ← Jetson pin  8 (TX)
 *   GND                  ← Jetson GND
 *
 * Protocol: fixed PACKET_SIZE frames, request/response (half-duplex in use).
 *   Jetson sends PACKET_SIZE bytes (CommandPacket)
 *   STM32 replies PACKET_SIZE bytes (ResponsePacket)
 *
 * 115200 baud, 8N1, no flow control.
 */

#pragma once
#include <stdint.h>
#include "packets.h"

/* Watchdog: if no frame arrives within this many ms → stop motor. */
#define UART_WATCHDOG_MS   1000u

void     UartComm_Init(void);
uint8_t  UartComm_IsFrameReady(void);
void     UartComm_GetCommand(CommandPacket_t *out);   /* also re-arms RX  */
void     UartComm_SetResponse(const ResponsePacket_t *rsp);
void     UartComm_SendResponse(void);                 /* blocking TX      */
uint32_t UartComm_MsSinceLastFrame(void);
