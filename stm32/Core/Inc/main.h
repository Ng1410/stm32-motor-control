/**
 * main.h — Peripheral handle declarations for STM32H750VBT6
 *
 * All .c modules (#include "main.h") get access to the HAL handles
 * and the Error_Handler symbol through this header.
 *
 * Pin assignments (must match main.c MX_GPIO_Init and your wiring):
 *
 *   PA0  TIM2_CH1  → TB6600 STEP
 *   PB1  GPIO out  → TB6600 DIR
 *   PB2  GPIO out  → TB6600 ENA   (active LOW)
 *   PB4  TIM3_CH1  → Encoder A    (quadrature, if used)
 *   PB5  TIM3_CH2  → Encoder B
 *   PB10 GPIO out  → Abs-enc CS   (if USE_ABSOLUTE_ENCODER)
 *   PB11 GPIO out  → Abs-enc CLK
 *   PB12 GPIO in   → Abs-enc DO
 *   PA2  USART2_TX → Jetson pin 10 (RX)
 *   PA3  USART2_RX ← Jetson pin  8 (TX)
 *   GND            ← Jetson GND
 */

#pragma once

#include "stm32h7xx_hal.h"
/* Force-include TIM after stm32h7xx_hal.h (base types ready).
 * On H7 HAL, conf.h is loaded before hal_def.h, so sub-headers included
 * from conf.h get their guards set before types resolve.  Explicit include
 * here is safe.
 * NOTE: IWDG is intentionally omitted — stm32h7xx_hal_iwdg.h is not present
 * in this project's HAL driver directory.  IWDG disabled for first run. */
#include "stm32h7xx_hal_tim.h"

/* ── Peripheral handles (defined in main.c, extern everywhere else) ─── */
extern UART_HandleTypeDef huart2;
extern TIM_HandleTypeDef  htim2;
#ifndef USE_ABSOLUTE_ENCODER
extern TIM_HandleTypeDef  htim3;
#endif

/* ── Error handler ─────────────────────────────────────────────────── */
void Error_Handler(void);
