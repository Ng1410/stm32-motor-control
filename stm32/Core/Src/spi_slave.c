/**
 * spi_slave.c — SPI1 DMA slave driver
 *
 * Transfer model:
 *   - HAL_SPI_TransmitReceive_DMA kicks off a 16-byte full-duplex transfer.
 *   - When complete, HAL calls HAL_SPI_TxRxCpltCallback.
 *   - Callback sets frame_ready flag and immediately re-arms the DMA.
 *   - Main loop processes rx_buf when frame_ready, then updates tx_buf.
 *
 * Thread safety: rx_buf / tx_buf are only touched inside the callback
 * (for arm) or from main loop (for read/write), never simultaneously.
 * A volatile flag is used as the handshake.
 */

#include "spi_slave.h"
#include "main.h"          /* hspi1 declared by CubeMX                   */
#include "packets.h"
#include <string.h>

/* ── Module state ─────────────────────────────────────────────────────── */
__attribute__((aligned(32))) static uint8_t rx_buf[SPI_PACKET_SIZE];
__attribute__((aligned(32))) static uint8_t tx_buf[SPI_PACKET_SIZE];
static volatile uint8_t  frame_ready = 0u;
static volatile uint32_t last_frame_tick = 0u;

/* Default idle response (before first motor status is available) */
static void fill_idle_response(void)
{
    ResponsePacket_t rsp = {0};
    rsp.start  = RSP_START_BYTE;
    rsp.status = STATUS_IDLE;
    rsp.crc    = crc8((const uint8_t *)&rsp, SPI_PACKET_SIZE - 1u);
    memcpy(tx_buf, &rsp, SPI_PACKET_SIZE);
}

/* ── Init ─────────────────────────────────────────────────────────────── */
void SpiSlave_Init(void)
{
    fill_idle_response();
    frame_ready     = 0u;
    last_frame_tick = HAL_GetTick();   /* prevent immediate watchdog trip  */
    SpiSlave_ArmTransfer();
}

/* ── Arm transfer — DMA mode ──────────────────────────────────────────── */
void SpiSlave_ArmTransfer(void)
{
    /* Flush tx_buf from D-cache to RAM so DMA reads the latest response.   */
    SCB_CleanDCache_by_Addr((uint32_t *)tx_buf, SPI_PACKET_SIZE);
    HAL_SPI_TransmitReceive_DMA(&hspi1, tx_buf, rx_buf, SPI_PACKET_SIZE);
}

/* ── DMA complete callback (called from DMA IRQ via HAL) ──────────────── */
void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi->Instance != SPI1) return;
    /* Invalidate rx_buf D-cache so CPU reads what DMA actually wrote.      */
    SCB_InvalidateDCache_by_Addr((uint32_t *)rx_buf, SPI_PACKET_SIZE);
    last_frame_tick = HAL_GetTick();
    frame_ready     = 1u;
}

/* ── Poll / access ────────────────────────────────────────────────────── */
uint8_t SpiSlave_IsFrameReady(void)
{
    return frame_ready;
}

void SpiSlave_GetCommand(CommandPacket_t *out)
{
    memcpy(out, rx_buf, SPI_PACKET_SIZE);
    frame_ready = 0u;
}

void SpiSlave_SetResponse(const ResponsePacket_t *rsp)
{
    memcpy(tx_buf, rsp, SPI_PACKET_SIZE);
}

uint32_t SpiSlave_MsSinceLastFrame(void)
{
    return HAL_GetTick() - last_frame_tick;
}
