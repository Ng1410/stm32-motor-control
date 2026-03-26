/**
 * encoder.c — Encoder driver with two compile-time backends:
 *
 *   DEFAULT (no flag):
 *     TIM3 quadrature encoder mode — PB4 (CH1), PB5 (CH2), AF2.
 *     32-bit virtual counter via software overflow tracking.
 *     Encoder_OverflowISR() must be called from TIM3_IRQHandler.
 *
 *   -DUSE_ABSOLUTE_ENCODER:
 *     Bit-bang SPI absolute encoder — PB10 CS, PB11 CLK, PB12 DO.
 *     Reads 10-bit position on every Encoder_GetRaw() call.
 *     Matches the original main.c.orig hardware (no rewiring needed).
 *     Encoder_OverflowISR() becomes a no-op.
 *
 * The public API (Encoder_Init / GetPosition / GetRaw / Zero / OverflowISR)
 * is identical in both backends — all callers remain unchanged.
 */

#include "encoder.h"
#include "main.h"   /* htim3 (quadrature), GPIO (absolute)                */

EncoderState_t encoder = {0};

/* ══════════════════════════════════════════════════════════════════════════
 * ABSOLUTE ENCODER BACKEND  (compile with -DUSE_ABSOLUTE_ENCODER)
 * ══════════════════════════════════════════════════════════════════════════ */
#ifdef USE_ABSOLUTE_ENCODER

/* Pin aliases — match MX_GPIO_Init in main.c */
#define ABS_CS_PORT   GPIOB
#define ABS_CS_PIN    GPIO_PIN_10
#define ABS_CLK_PORT  GPIOB
#define ABS_CLK_PIN   GPIO_PIN_11
#define ABS_DO_PORT   GPIOB
#define ABS_DO_PIN    GPIO_PIN_12

/* Short busy-wait — adjust loop count if pulses look wrong on a scope.
 * At 64 MHz, 200 iterations ≈ 3–10 µs depending on optimisation level. */
#define ABS_DELAY()  do { for (volatile int _d = 0; _d < 200; _d++); } while(0)

/* Read the 10-bit raw value from the absolute encoder via bit-bang SPI.
 * Protocol: CS low → 11 falling CLK edges, sample DO after each fall → CS high.
 * First bit is a dummy — discarded via mask.  MSB first. */
static int32_t _abs_read_raw(void)
{
    uint16_t value = 0u;

    HAL_GPIO_WritePin(ABS_CS_PORT,  ABS_CS_PIN,  GPIO_PIN_RESET); /* CS↓  */
    ABS_DELAY();

    for (int i = 0; i < 11; i++) {
        HAL_GPIO_WritePin(ABS_CLK_PORT, ABS_CLK_PIN, GPIO_PIN_RESET); /* ↓ */
        ABS_DELAY();

        value <<= 1u;
        if (HAL_GPIO_ReadPin(ABS_DO_PORT, ABS_DO_PIN))
            value |= 1u;                                    /* sample bit   */

        HAL_GPIO_WritePin(ABS_CLK_PORT, ABS_CLK_PIN, GPIO_PIN_SET);  /* ↑  */
        ABS_DELAY();
    }

    HAL_GPIO_WritePin(ABS_CS_PORT, ABS_CS_PIN, GPIO_PIN_SET);     /* CS↑  */
    ABS_DELAY();

    return (int32_t)(value & 0x03FFu);   /* discard dummy MSB → 0–1023     */
}

void Encoder_Init(void)
{
    /* GPIO already configured by MX_GPIO_Init (main.c) */
    encoder.overflow    = 0;
    encoder.zero_raw    = _abs_read_raw();  /* treat power-on position as 0 */
    encoder.position    = 0;
    encoder.type        = ENC_TYPE_ABSOLUTE_SPI;
    encoder.initialized = 1u;
}

int32_t Encoder_GetRaw(void)
{
    return _abs_read_raw();
}

int32_t Encoder_GetPosition(void)
{
    return Encoder_GetRaw() - encoder.zero_raw;
}

void Encoder_Zero(void)
{
    encoder.zero_raw = Encoder_GetRaw();
    encoder.position = 0;
}

void Encoder_OverflowISR(void)
{
    /* No-op for absolute encoder — no overflow possible on 10-bit sensor  */
}

/* ══════════════════════════════════════════════════════════════════════════
 * QUADRATURE (TIM3) BACKEND  (default, no compile flag)
 * ══════════════════════════════════════════════════════════════════════════ */
#else  /* !USE_ABSOLUTE_ENCODER */

void Encoder_Init(void)
{
    encoder.overflow    = 0;
    encoder.zero_raw    = 0;
    encoder.position    = 0;
    encoder.type        = ENC_TYPE_INCREMENTAL;
    encoder.initialized = 1u;

    /* CubeMX already called MX_TIM3_Init() — just start counting         */
    HAL_TIM_Encoder_Start_IT(&htim3, TIM_CHANNEL_ALL);
}

int32_t Encoder_GetRaw(void)
{
    /*
     * Disable IRQ for the minimum time needed to read the 32-bit virtual
     * count consistently.  The race is between this read and the overflow
     * ISR incrementing encoder.overflow.  The CNT read itself is atomic.
     */
    __disable_irq();
    int32_t raw = encoder.overflow + (int16_t)(__HAL_TIM_GET_COUNTER(&htim3));
    __enable_irq();
    return raw;
}

int32_t Encoder_GetPosition(void)
{
    return Encoder_GetRaw() - encoder.zero_raw;
}

void Encoder_Zero(void)
{
    encoder.zero_raw = Encoder_GetRaw();
    encoder.position = 0;
}

void Encoder_OverflowISR(void)
{
    /*
     * TIM3 UPDATE fires on counter overflow (65535→0) or underflow (0→65535).
     * CR1.DIR tells us which direction:
     *   DIR=0 up-counting   → overflow  → add 65536
     *   DIR=1 down-counting → underflow → subtract 65536
     */
    if (htim3.Instance->CR1 & TIM_CR1_DIR)
        encoder.overflow -= 65536;
    else
        encoder.overflow += 65536;
}

#endif /* USE_ABSOLUTE_ENCODER */
