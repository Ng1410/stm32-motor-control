/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Motor + Encoder + UART Comm — STM32H750VBT6
  *
  * WIRING
  *   PA0  TIM2_CH1  → TB6600 STEP
  *   PB1  GPIO out  → TB6600 DIR
  *   PB2  GPIO out  → TB6600 ENA (active LOW)
  *
  *   USART2 (Jetson ↔ STM32)
  *   PA2  USART2_TX (AF7) → Jetson pin 10 (RX)
  *   PA3  USART2_RX (AF7) ← Jetson pin  8 (TX)
  *   GND                  ← Jetson GND
  *
  *   Absolute encoder (if USE_ABSOLUTE_ENCODER)
  *   PB10 CS, PB11 CLK, PB12 DO
  *
  *   Quadrature encoder (if NOT USE_ABSOLUTE_ENCODER)
  *   PB4 TIM3_CH1, PB5 TIM3_CH2
  ******************************************************************************
  */
/* USER CODE END Header */

#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include "packets.h"
#include "motor.h"
#include "uart_comm.h"
#include "encoder.h"
#include "calibration.h"
#include "control_loop.h"
#include "persistent_state.h"
#include "fault_manager.h"
/* USER CODE END Includes */

/* Private variables ---------------------------------------------------------*/
UART_HandleTypeDef huart2;
TIM_HandleTypeDef  htim2;
#ifndef USE_ABSOLUTE_ENCODER
TIM_HandleTypeDef  htim3;
#endif

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void PeriphCommonClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_Init(void);
static void MX_TIM2_Init(void);
#ifndef USE_ABSOLUTE_ENCODER
static void MX_TIM3_Init(void);
#endif

/* USER CODE BEGIN PFP */
static void user_init(void);
static void user_loop(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

static void user_init(void)
{
    Persist_Init();
    Motor_Init();
    Encoder_Init();
    Calib_Init();
    ControlLoop_Init();
    FaultMgr_Init();
    UartComm_Init();
}

static void user_loop(void)
{
    if (UartComm_MsSinceLastFrame() > UART_WATCHDOG_MS) {
        Motor_Stop(1);
        motor.error_flags |= ERR_WATCHDOG;
    }

    if (UartComm_IsFrameReady()) {
        CommandPacket_t cmd;
        UartComm_GetCommand(&cmd);   /* copies frame + re-arms RX */

        uint8_t valid = 1u;

        if (cmd.start != CMD_START_BYTE) {
            motor.error_flags |= ERR_OVERRUN;
            valid = 0u;
        }

        if (valid &&
            crc8((const uint8_t *)&cmd, PACKET_SIZE - 1u) != cmd.crc) {
            motor.error_flags |= ERR_CRC;
            valid = 0u;
        }

        FaultMgr_OnFrame(valid);

        if (valid) {
            motor.error_flags = ERR_NONE;
            Motor_ExecuteCommand(&cmd);
        }

        ResponsePacket_t rsp;
        if (valid && cmd.command == CMD_GET_CALIB)
            Motor_FillCalibResponse(&rsp);
        else if (valid && cmd.command == CMD_GET_FAULTS)
            Motor_FillFaultResponse(&rsp);
        else
            Motor_FillResponse(&rsp);

        UartComm_SetResponse(&rsp);
        UartComm_SendResponse();
    }

    ControlLoop_Tick();
    FaultMgr_Tick();
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  MPU_Config();
  HAL_Init();
  SystemClock_Config();
  PeriphCommonClock_Config();

  MX_GPIO_Init();
  MX_USART2_Init();
  MX_TIM2_Init();
#ifndef USE_ABSOLUTE_ENCODER
  MX_TIM3_Init();
#endif

  user_init();

  while (1)
  {
    user_loop();
  }
}

/**
  * @brief System Clock Configuration — HSI 64 MHz, no PLL, SCALE3
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  while (!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  RCC_OscInitStruct.OscillatorType      = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState            = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState        = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK
                                   | RCC_CLOCKTYPE_SYSCLK
                                   | RCC_CLOCKTYPE_PCLK1
                                   | RCC_CLOCKTYPE_PCLK2
                                   | RCC_CLOCKTYPE_D3PCLK1
                                   | RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.SYSCLKDivider  = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider  = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV1;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief Peripherals Common Clock Configuration
  * @retval None
  */
void PeriphCommonClock_Config(void)
{
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};

  PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_CKPER;
  PeriphClkInitStruct.CkperClockSelection  = RCC_CLKPSOURCE_HSI;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief USART2 Initialization — 115200 8N1, PA2 TX / PA3 RX (AF7)
  * @retval None
  */
static void MX_USART2_Init(void)
{
  __HAL_RCC_USART2_CLK_ENABLE();

  huart2.Instance                    = USART2;
  huart2.Init.BaudRate               = 115200;
  huart2.Init.WordLength             = UART_WORDLENGTH_8B;
  huart2.Init.StopBits               = UART_STOPBITS_1;
  huart2.Init.Parity                 = UART_PARITY_NONE;
  huart2.Init.Mode                   = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl              = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling           = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling         = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;

  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }

  HAL_NVIC_SetPriority(USART2_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(USART2_IRQn);
}

/**
  * @brief TIM2 Initialization — PWM on PA0 (TIM2_CH1) for STEP pulses
  * @retval None
  */
static void MX_TIM2_Init(void)
{
  TIM_OC_InitTypeDef sConfigOC = {0};

  htim2.Instance               = TIM2;
  htim2.Init.Prescaler         = 63;          /* 64 MHz / 64 = 1 MHz tick  */
  htim2.Init.CounterMode       = TIM_COUNTERMODE_UP;
  htim2.Init.Period            = 49999;        /* placeholder, set at runtime */
  htim2.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;

  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }

  sConfigOC.OCMode     = TIM_OCMODE_PWM1;
  sConfigOC.Pulse      = 5;                   /* 5 µs step pulse           */
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;

  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }

  __HAL_TIM_ENABLE_IT(&htim2, TIM_IT_UPDATE);
  HAL_TIM_MspPostInit(&htim2);
}

#ifndef USE_ABSOLUTE_ENCODER
/**
  * @brief TIM3 Initialization — quadrature encoder on PB4/PB5
  * @retval None
  */
static void MX_TIM3_Init(void)
{
  TIM_Encoder_InitTypeDef sConfig = {0};

  htim3.Instance               = TIM3;
  htim3.Init.Prescaler         = 0;
  htim3.Init.CounterMode       = TIM_COUNTERMODE_UP;
  htim3.Init.Period            = 65535;
  htim3.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

  sConfig.EncoderMode  = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity  = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter    = 0x06;
  sConfig.IC2Polarity  = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter    = 0x06;

  if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  __HAL_TIM_ENABLE_IT(&htim3, TIM_IT_UPDATE);
}
#endif

/**
  * @brief GPIO Initialization
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* PB1 DIR (reset = CCW), PB2 ENA (set = disabled) */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_SET);

  GPIO_InitStruct.Pin   = GPIO_PIN_1 | GPIO_PIN_2;
  GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull  = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

#ifdef USE_ABSOLUTE_ENCODER
  /* PB10 CS (idle HIGH), PB11 CLK (idle HIGH), PB12 DO (input) */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10 | GPIO_PIN_11, GPIO_PIN_SET);

  GPIO_InitStruct.Pin   = GPIO_PIN_10 | GPIO_PIN_11;
  GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull  = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  GPIO_InitStruct.Pin  = GPIO_PIN_12;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
#else
  /* PB4 TIM3_CH1, PB5 TIM3_CH2 — quadrature encoder inputs */
  GPIO_InitStruct.Pin       = GPIO_PIN_4 | GPIO_PIN_5;
  GPIO_InitStruct.Mode      = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull      = GPIO_PULLUP;
  GPIO_InitStruct.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF2_TIM3;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
#endif

  /* PA2 USART2_TX, PA3 USART2_RX (AF7) */
  GPIO_InitStruct.Pin       = GPIO_PIN_2 | GPIO_PIN_3;
  GPIO_InitStruct.Mode      = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull      = GPIO_PULLUP;
  GPIO_InitStruct.Speed     = GPIO_SPEED_FREQ_MEDIUM;
  GPIO_InitStruct.Alternate = GPIO_AF7_USART2;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
}

/* Post-init MSP (called by HAL_TIM_PWM_Init to configure output pins) -------*/
void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if (htim->Instance == TIM2) {
    __HAL_RCC_GPIOA_CLK_ENABLE();
    /* PA0 → TIM2_CH1 (STEP pulse output) */
    GPIO_InitStruct.Pin       = GPIO_PIN_0;
    GPIO_InitStruct.Mode      = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull      = GPIO_NOPULL;
    GPIO_InitStruct.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF1_TIM2;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
  }
}

/* IRQ handlers --------------------------------------------------------------*/
void USART2_IRQHandler(void)
{
  HAL_UART_IRQHandler(&huart2);
}

void TIM2_IRQHandler(void)
{
  uint32_t sr = htim2.Instance->SR;
  htim2.Instance->SR = ~sr;

  if (sr & TIM_SR_UIF) {
    Motor_StepISR();
  }
}

#ifndef USE_ABSOLUTE_ENCODER
void TIM3_IRQHandler(void)
{
  if (__HAL_TIM_GET_FLAG(&htim3, TIM_FLAG_UPDATE) &&
      __HAL_TIM_GET_IT_SOURCE(&htim3, TIM_IT_UPDATE))
  {
    __HAL_TIM_CLEAR_IT(&htim3, TIM_IT_UPDATE);
    Encoder_OverflowISR();
  }
}
#endif

/* MPU Configuration ---------------------------------------------------------*/
void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  HAL_MPU_Disable();

  MPU_InitStruct.Enable           = MPU_REGION_ENABLE;
  MPU_InitStruct.Number           = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress      = 0x0;
  MPU_InitStruct.Size             = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField     = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec      = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable      = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable      = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable     = MPU_ACCESS_NOT_BUFFERABLE;
  HAL_MPU_ConfigRegion(&MPU_InitStruct);

  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
  (void)file;
  (void)line;
}
#endif
