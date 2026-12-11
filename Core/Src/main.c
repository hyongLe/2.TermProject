/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */
/**
 * ADC 취득 + 20kHz PWM 출력 + UART 전송 시스템  (NUCLEO-F103RB, HAL)
 *
 *   TIM3 (1kHz TRGO) -> ADC1_IN1 (PA1) -> DMA -> 이동 평균 -> 감마 보정 -> TIM2_CH1 PWM (PA0) 듀티
 *                                                                      -> USART2 로 ADC / 듀티 전송 (0.5초마다)
 *
 *   입력 : PA1 (ADC1_IN1)  가변저항 또는 AD2 파형 발생기. 0 ~ 3.3V 를 넘기지 않는다.
 *   출력 : PA0 (TIM2_CH1)  20kHz PWM -> 저항(330Ω) -> LED -> GND
 *          PA4 (ADC_TICK)  ADC 변환이 끝날 때마다 반전. 1ms 마다 에지 -> 500Hz 구형파면 샘플링 1kHz
 *          PA5 (LD2)       버튼을 누를 때마다 반전
 *   버튼 : PC13 (B1)       누르면 IWDG 갱신을 멈춰 약 2초 뒤 리셋되는지 시험
 *
 * 계산 (SYSCLK = HSE 8MHz x 9 = 72MHz, APB2 = 72MHz, APB1 = 36MHz, TIM2/TIM3 클럭 = 36MHz x 2 = 72MHz)
 *   PWM    : 72MHz / ((0+1) x (3599+1))  = 20kHz   (TIM2 PSC = 0,  ARR = 3599)
 *   듀티   : CCR1 = D(%) x (ARR+1) / 100           (분해능 1/3600)
 *   샘플링 : 72MHz / ((71+1) x (999+1))  = 1kHz    (TIM3 PSC = 71, ARR = 999, TRGO = Update)
 *   ADC    : 72MHz / 6 = 12MHz, (239.5 + 12.5) / 12MHz = 21us < 1ms
 *   IWDG   : 64 x (1249+1) / 40kHz = 2.0s          (LSI 는 30 ~ 60kHz 이므로 실제 1.3 ~ 2.7s)
 *   감마   : duty = (adc/4095)^2 x 1000 = adc x adc / 16765 (0.1% 단위 정수 연산)
 *
 * ISR: DMA1_Channel1 전송 완료(1kHz)에서 PA4 반전과 이동 평균만 하고, 나머지는 main 루프(약 20ms 주기)가 처리한다.
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define ADC_AVG_SIZE  8U   /* 이동 평균 샘플 수 (2의 거듭제곱), 1kHz 에서 8ms 구간 */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

IWDG_HandleTypeDef hiwdg;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
static volatile uint16_t adc_val;        /* DMA 가 1ms 마다 갱신 */
static volatile uint32_t adc_filtered;   /* 이동 평균 결과 (ISR 이 쓰고 main 이 읽음) */

static uint8_t iwdg_test_mode = 0U;

static GPIO_PinState button_last_sample = GPIO_PIN_SET;
static GPIO_PinState button_stable_state = GPIO_PIN_SET;
static uint32_t button_change_tick = 0U;


/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM2_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM3_Init(void);
static void MX_IWDG_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
  uint32_t filtered = 0, last_out = 0xFFFF;
  char msg[64];
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_TIM2_Init();
  MX_USART2_UART_Init();
  MX_TIM3_Init();
  MX_IWDG_Init();
  /* USER CODE BEGIN 2 */
  const char boot_msg[] = "UART INIT OK\r\n";
HAL_UART_Transmit(&huart2,
                  (uint8_t *)boot_msg,
                  sizeof(boot_msg) - 1U,
                  100);

/* PWM을 먼저 시작해 ADC 문제와 분리해서 시험 */
if (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1) != HAL_OK)
{
    Error_Handler();
}

  if (HAL_ADCEx_Calibration_Start(&hadc1) != HAL_OK)
{
    Error_Handler();
}

  if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)&adc_val, 1) != HAL_OK)
{
    Error_Handler();
}

/* ADC 변환을 시작시키는 TIM3를 마지막에 시작 */
  if (HAL_TIM_Base_Start(&htim3) != HAL_OK)
{
    Error_Handler();
}

  uint32_t t_print = HAL_GetTick();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    GPIO_PinState button_now =
        HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13);

    /* 입력이 바뀌면 안정화 시간을 다시 세기 시작 */
    if (button_now != button_last_sample)
    {
        button_last_sample = button_now;
        button_change_tick = HAL_GetTick();
    }

    /* 30 ms 동안 같은 상태면 유효한 버튼 상태로 인정 */
    if ((HAL_GetTick() - button_change_tick) >= 30U &&
        button_stable_state != button_last_sample)
    {
        button_stable_state = button_last_sample;

        /* PC13이 LOW가 된 순간, 즉 버튼을 누른 순간 한 번만 실행 */
        if (button_stable_state == GPIO_PIN_RESET)
        {
            HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);

            const char button_msg[] = "B1 PRESSED: LD2 toggled\r\n";
            HAL_UART_Transmit(&huart2,
                              (uint8_t *)button_msg,
                              sizeof(button_msg) - 1U,
                              100);

            iwdg_test_mode = 1U;
        }
    }
    HAL_Delay(20);

    /* 1) 이동 평균은 HAL_ADC_ConvCpltCallback() 에서 1kHz 로 계산한다 */
    filtered = adc_filtered;

    /* 2) 감마 보정 후 3) 히스테리시스: 새 듀티가 이전 출력과 3 이상 다를 때만 갱신 (0 과 1000 은 즉시 반영) */
    uint32_t duty = (filtered * filtered) / 16765U;
    if (duty > 1000U) duty = 1000U;
    if (last_out == 0xFFFF || (duty > last_out + 2U) || (duty + 2U < last_out) || duty == 0U || duty == 1000U)
    {
      last_out = duty;
      /* CCR1 = D x (ARR+1), duty 는 0.1% 단위 */
      __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1,
                            duty * (__HAL_TIM_GET_AUTORELOAD(&htim2) + 1U) / 1000U);
   }

    if (HAL_GetTick() - t_print >= 500)
    {
      t_print += 500;
      int n = snprintf(msg, sizeof msg, "adc=%4lu  duty=%3lu.%lu%%\r\n", (unsigned long)filtered,
                       (unsigned long)(last_out / 10), (unsigned long)(last_out % 10));
      HAL_UART_Transmit(&huart2, (uint8_t *)msg, (uint16_t)n, 100);
    }
     if (iwdg_test_mode == 0U)
    {
        HAL_IWDG_Refresh(&hiwdg);
    }
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSI|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIGCONV_T3_TRGO;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_239CYCLES_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */
  /* CONT = 0, EXTSEL = TIM3_TRGO (1kHz 마다 1회 변환), SQR3.SQ1 = CH1 (PA1), 샘플링 239.5 사이클
   * ADC 클럭은 SystemClock_Config() 에서 72MHz / 6 = 12MHz (최대 14MHz) */
  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief IWDG Initialization Function
  * @param None
  * @retval None
  */
static void MX_IWDG_Init(void)
{

  /* USER CODE BEGIN IWDG_Init 0 */

  /* USER CODE END IWDG_Init 0 */

  /* USER CODE BEGIN IWDG_Init 1 */

  /* USER CODE END IWDG_Init 1 */
  hiwdg.Instance = IWDG;
  hiwdg.Init.Prescaler = IWDG_PRESCALER_64;
  hiwdg.Init.Reload = 1249;
  if (HAL_IWDG_Init(&hiwdg) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN IWDG_Init 2 */

  /* USER CODE END IWDG_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 3599;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */
  /* TIM2: 72MHz / (PSC+1 = 1) / (ARR+1 = 3600) = 20kHz PWM, CCR1 = 0..3600 (듀티 0..100%) */
  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 71;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */
  /* TIM3: 72MHz / (PSC+1 = 72) / (ARR+1 = 1000) = 1kHz, Update 이벤트(TRGO)가 ADC1 변환을 시작 */
  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, ADC_TICK_Pin|LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : ADC_TICK_Pin LD2_Pin */
  GPIO_InitStruct.Pin = ADC_TICK_Pin|LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
/**
  * @brief ADC 변환 1회 완료 (DMA1_Channel1 전송 완료 인터럽트, 1kHz)
  */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  static uint32_t hist[ADC_AVG_SIZE];
  static uint32_t sum, idx;

  if (hadc->Instance != ADC1)
  {
    return;
  }

  /* 샘플링 주기 측정용: 1ms 마다 반전 -> AD2 에서 500Hz 구형파 */
  HAL_GPIO_TogglePin(ADC_TICK_GPIO_Port, ADC_TICK_Pin);

  /* 이동 평균 (링 버퍼로 합계를 유지) */
  sum -= hist[idx];
  hist[idx] = adc_val;
  sum += hist[idx];
  idx = (idx + 1U) % ADC_AVG_SIZE;
  adc_filtered = sum / ADC_AVG_SIZE;
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1) {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line
     number, ex: printf("Wrong parameters value: file %s on line %d\r\n", file,
     line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
