/* USER CODE BEGIN Header */
/**
 * stm32h7xx_hal_conf.h — HAL module selection for STM32H750
 *
 * For H7 HAL: this file ONLY defines the HAL_XXX_MODULE_ENABLED macros.
 * stm32h7xx_hal.h reads conf.h first, then includes stm32h7xx_hal_def.h,
 * then includes the module sub-headers itself.  If conf.h tries to include
 * sub-headers directly (before def.h is in scope) the include guards get
 * set before types are available and TIM/IWDG types are lost.
 *
 * Used modules in this project:
 *   GPIO, DMA, CORTEX, EXTI, FLASH, PWR, RCC, SPI, TIM
 *
 * DO NOT add #include lines here — CubeMX will regenerate this file.
 * Sub-header includes belong in main.h (after stm32h7xx_hal.h).
 */
/* USER CODE END Header */

#ifndef STM32H7xx_HAL_CONF_H
#define STM32H7xx_HAL_CONF_H

#ifdef __cplusplus
extern "C" {
#endif

/* ── HAL module enable ──────────────────────────────────────────────────── */
#define HAL_MODULE_ENABLED
#define HAL_CORTEX_MODULE_ENABLED
#define HAL_DMA_MODULE_ENABLED
#define HAL_EXTI_MODULE_ENABLED
#define HAL_FLASH_MODULE_ENABLED
#define HAL_GPIO_MODULE_ENABLED
/* HAL_IWDG_MODULE_ENABLED — disabled, stm32h7xx_hal_iwdg.h not in project */
#define HAL_PWR_MODULE_ENABLED
#define HAL_RCC_MODULE_ENABLED
#define HAL_SPI_MODULE_ENABLED
#define HAL_TIM_MODULE_ENABLED

/* ── Oscillator / VDD values ────────────────────────────────────────────── */
#if !defined(HSE_VALUE)
#define HSE_VALUE             25000000UL
#endif
#if !defined(HSE_STARTUP_TIMEOUT)
#define HSE_STARTUP_TIMEOUT   100UL
#endif
#if !defined(HSI_VALUE)
#define HSI_VALUE             64000000UL
#endif
#if !defined(CSI_VALUE)
#define CSI_VALUE              4000000UL
#endif
#if !defined(LSI_VALUE)
#define LSI_VALUE                32000UL
#endif
#if !defined(LSE_VALUE)
#define LSE_VALUE                32768UL
#endif
#if !defined(LSE_STARTUP_TIMEOUT)
#define LSE_STARTUP_TIMEOUT   5000UL
#endif
#if !defined(EXTERNAL_CLOCK_VALUE)
#define EXTERNAL_CLOCK_VALUE  12288000UL
#endif

/* ── SysTick / HAL tick frequency ────────────────────────────────────────── */
#define TICK_INT_PRIORITY     ((uint32_t)15UL)

/* ── VDD in mV ───────────────────────────────────────────────────────────── */
#define VDD_VALUE             3300UL

/* ── Misc ────────────────────────────────────────────────────────────────── */
#define USE_RTOS              0
#define USE_SD_TRANSCEIVER    0U
#define USE_SPI_CRC           0U

/* ── Ethernet PHY (unused, kept to avoid compile errors in HAL) ─────────── */
#define ETH_TX_DESC_CNT       4U
#define ETH_RX_DESC_CNT       4U
#define ETH_MAC_ADDR0         2U
#define ETH_MAC_ADDR1         0U
#define ETH_MAC_ADDR2         0U
#define ETH_MAC_ADDR3         0U
#define ETH_MAC_ADDR4         0U
#define ETH_MAC_ADDR5         0U

/* ── Sub-header includes (required by this HAL version) ─────────────────── */
#ifdef HAL_RCC_MODULE_ENABLED
  #include "stm32h7xx_hal_rcc.h"
  #include "stm32h7xx_hal_rcc_ex.h"
#endif
#ifdef HAL_GPIO_MODULE_ENABLED
  #include "stm32h7xx_hal_gpio.h"
#endif
#ifdef HAL_DMA_MODULE_ENABLED
  #include "stm32h7xx_hal_dma.h"
  #include "stm32h7xx_hal_dma_ex.h"
#endif
#ifdef HAL_CORTEX_MODULE_ENABLED
  #include "stm32h7xx_hal_cortex.h"
#endif
#ifdef HAL_EXTI_MODULE_ENABLED
  #include "stm32h7xx_hal_exti.h"
#endif
#ifdef HAL_FLASH_MODULE_ENABLED
  #include "stm32h7xx_hal_flash.h"
  #include "stm32h7xx_hal_flash_ex.h"
#endif
#ifdef HAL_PWR_MODULE_ENABLED
  #include "stm32h7xx_hal_pwr.h"
  #include "stm32h7xx_hal_pwr_ex.h"
#endif
#ifdef HAL_SPI_MODULE_ENABLED
  #include "stm32h7xx_hal_spi.h"
  #include "stm32h7xx_hal_spi_ex.h"
#endif
#ifdef HAL_TIM_MODULE_ENABLED
  #include "stm32h7xx_hal_tim.h"
  #include "stm32h7xx_hal_tim_ex.h"
#endif

/* ── Assert (disabled for release) ─────────────────────────────────────── */
/* #define USE_FULL_ASSERT */
#ifdef USE_FULL_ASSERT
  #define assert_param(expr) ((expr) ? (void)0U : assert_failed((uint8_t *)__FILE__, __LINE__))
  void assert_failed(uint8_t *file, uint32_t line);
#else
  #define assert_param(expr) ((void)0U)
#endif

#ifdef __cplusplus
}
#endif

#endif /* STM32H7xx_HAL_CONF_H */
