/**
 * encoder.h — Quadrature encoder abstraction
 *
 * Current backend: TIM3 hardware encoder mode (X4 counting)
 *   CH1: PB4  (TIM3_CH1, AF2 — partial remap, avoids SPI1 pins)
 *   CH2: PB5  (TIM3_CH2, AF2)
 *
 * Overflow is tracked in software via the TIM3 Update interrupt, giving
 * a full 32-bit signed position range (~±2 billion counts).
 *
 * CubeMX config:
 *   TIM3 → Encoder Mode (Combined Channels Encoder Mode)
 *   Prescaler: 0
 *   Counter Period (ARR): 65535
 *   IC1/IC2 Filter: 0x06  (noise rejection ~12 samples @ 84 MHz)
 *   IC1/IC2 Polarity: Rising
 *   NVIC: TIM3 global interrupt enabled (for overflow tracking)
 *   GPIO: PB4 → TIM3_CH1 AF2, PB5 → TIM3_CH2 AF2
 *
 * Absolute encoder (future):
 *   Replace Encoder_ReadHardware() with SPI/I2C read.
 *   All higher layers remain unchanged.
 */

#pragma once
#include <stdint.h>

typedef enum {
    ENC_TYPE_INCREMENTAL = 0,  /* TIM3 quadrature (current)              */
    ENC_TYPE_ABSOLUTE_SPI,     /* e.g. AS5048A (future)                  */
} EncoderType_t;

typedef struct {
    volatile int32_t  position;    /* counts from zero point              */
    volatile int32_t  overflow;    /* software overflow accumulator       */
    int32_t           zero_raw;    /* hardware count at last Encoder_Zero */
    EncoderType_t     type;
    uint8_t           initialized;
} EncoderState_t;

extern EncoderState_t encoder;

/* ── API ──────────────────────────────────────────────────────────────── */
void    Encoder_Init(void);
int32_t Encoder_GetPosition(void);   /* counts relative to zero           */
int32_t Encoder_GetRaw(void);        /* raw hardware count (no zero bias) */
void    Encoder_Zero(void);          /* set current position as zero      */
void    Encoder_OverflowISR(void);   /* call from TIM3_IRQHandler         */
