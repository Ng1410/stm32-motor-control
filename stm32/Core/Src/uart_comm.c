/**
 * uart_comm.c — USART2 interrupt-driven comm driver
 *
 * Flow:
 *   UartComm_Init() arms HAL_UART_Receive_IT for PACKET_SIZE bytes.
 *   HAL_UART_RxCpltCallback fires when a full frame arrives:
 *     → sets frame_ready, updates watchdog tick.
 *   Main loop calls IsFrameReady(), then GetCommand() which copies the
 *     buffer and immediately re-arms RX for the next frame.
 *   Main loop builds response, calls SetResponse() + SendResponse()
 *     (blocking HAL_UART_Transmit, ~1.4 ms at 115200 for 16 bytes).
 */

#include "uart_comm.h"
#include "main.h"       /* huart2 declared in main.c */
#include "packets.h"
#include <string.h>

/* ── Module state ─────────────────────────────────────────────────────── */
static uint8_t  rx_buf[PACKET_SIZE];
static uint8_t  tx_buf[PACKET_SIZE];
static volatile uint8_t  frame_ready     = 0u;
static volatile uint32_t last_frame_tick = 0u;

static void fill_idle_response(void)
{
    ResponsePacket_t rsp = {0};
    rsp.start  = RSP_START_BYTE;
    rsp.status = STATUS_IDLE;
    rsp.crc    = crc8((const uint8_t *)&rsp, PACKET_SIZE - 1u);
    memcpy(tx_buf, &rsp, PACKET_SIZE);
}

/* ── Init ─────────────────────────────────────────────────────────────── */
void UartComm_Init(void)
{
    fill_idle_response();
    frame_ready      = 0u;
    last_frame_tick  = HAL_GetTick();   /* prevent immediate watchdog trip  */
    HAL_UART_Receive_IT(&huart2, rx_buf, PACKET_SIZE);
}

/* ── RX complete callback (called from USART2 IRQ via HAL) ───────────── */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART2) return;
    last_frame_tick = HAL_GetTick();
    frame_ready     = 1u;
    /* RX is re-armed in UartComm_GetCommand after the frame is consumed. */
}

/* ── Poll / access ────────────────────────────────────────────────────── */
uint8_t UartComm_IsFrameReady(void)
{
    return frame_ready;
}

void UartComm_GetCommand(CommandPacket_t *out)
{
    memcpy(out, rx_buf, PACKET_SIZE);
    frame_ready = 0u;
    /* Re-arm RX for next frame now that rx_buf has been copied out.      */
    HAL_UART_Receive_IT(&huart2, rx_buf, PACKET_SIZE);
}

void UartComm_SetResponse(const ResponsePacket_t *rsp)
{
    memcpy(tx_buf, rsp, PACKET_SIZE);
}

void UartComm_SendResponse(void)
{
    HAL_UART_Transmit(&huart2, tx_buf, PACKET_SIZE, 10u);  /* 10 ms timeout */
}

uint32_t UartComm_MsSinceLastFrame(void)
{
    return HAL_GetTick() - last_frame_tick;
}
