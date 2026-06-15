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
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
CAN_HandleTypeDef hcan1;

TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
CAN_RxHeaderTypeDef RxHeader;
uint8_t             RxData[8];
volatile uint8_t    rxFlag      = 0;
volatile uint32_t   rxCounter   = 0;
CAN_TxHeaderTypeDef TxHeader;
uint8_t             TxData[8];
uint32_t            TxMailbox;

// ── Wiper state ───────────────────────────────────────────────
uint8_t  wiperMode      = 0;      // current mode 0-4
uint8_t  wiperActive    = 0;      // 1 = sweeping
int16_t  sweepAngle     = 90;     // current angle 0-180
int8_t   sweepDirection = 1;      // +1 or -1
uint32_t sweepLastTick  = 0;      // last step timestamp
uint32_t intermitLastTick = 0;    // for intermittent pause timing
uint8_t  intermitPhase  = 0;      // 0=sweeping, 1=paused

// ── Sweep speed per mode (milliseconds between each 2deg step)
// Lower = faster sweep
const uint16_t sweepDelay[5] = {
  0,    // mode 0: OFF (unused)
  25,   // mode 1: INTERMITTENT (slow step speed but with pauses)
  18,   // mode 2: SLOW
  10,   // mode 3: MEDIUM
  4     // mode 4: FAST
};

// ── Intermittent pause duration (ms between sweeps) ──────────
const uint16_t intermitPause[5] = {
  0,     // OFF
  3000,  // INTERMITTENT: 3 second pause between sweeps
  0,     // SLOW: continuous
  0,     // MEDIUM: continuous
  0      // FAST: continuous
};
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_CAN1_Init(void);
static void MX_TIM2_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
#ifdef __GNUC__
int __io_putchar(int ch)
#else
int fputc(int ch, FILE *f)
#endif
{
  HAL_UART_Transmit(&huart2, (uint8_t *)&ch, 1, 100);
  return ch;
}

// ── Set servo angle 0-180 degrees ────────────────────────────
void Servo_SetAngle(uint8_t angle)
{
  if (angle > 180) angle = 180;
  // Map 0-180 deg → 1000-2000 us pulse (at 1MHz timer = 1 count per us)
  uint32_t pulse = 1000 + ((uint32_t)angle * 1000 / 180);
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, pulse);
}

void Servo_Park(void)
{
  Servo_SetAngle(90);   // center position = wipers parked
}

const char* GetModeName(uint8_t mode)
{
  switch(mode)
  {
    case 0: return "OFF";
    case 1: return "INTERMITTENT";
    case 2: return "SLOW";
    case 3: return "MEDIUM";
    case 4: return "FAST";
    default: return "UNKNOWN";
  }
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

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
  MX_USART2_UART_Init();
  MX_CAN1_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  CAN_FilterTypeDef sFilterConfig;
  sFilterConfig.FilterBank           = 0;
  sFilterConfig.FilterMode           = CAN_FILTERMODE_IDMASK;
  sFilterConfig.FilterScale          = CAN_FILTERSCALE_32BIT;
  sFilterConfig.FilterIdHigh         = 0x0000;
  sFilterConfig.FilterIdLow          = 0x0000;
  sFilterConfig.FilterMaskIdHigh     = 0x0000;
  sFilterConfig.FilterMaskIdLow      = 0x0000;
  sFilterConfig.FilterFIFOAssignment = CAN_RX_FIFO0;
  sFilterConfig.FilterActivation     = ENABLE;
  sFilterConfig.SlaveStartFilterBank = 14;

  if (HAL_CAN_ConfigFilter(&hcan1, &sFilterConfig) != HAL_OK) { Error_Handler(); }
  if (HAL_CAN_Start(&hcan1) != HAL_OK)                        { Error_Handler(); }
  if (HAL_CAN_ActivateNotification(&hcan1,
      CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)                 { Error_Handler(); }

  // ── Start servo PWM ──────────────────────────────────────────
  if (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1) != HAL_OK)     { Error_Handler(); }
  Servo_Park();

  printf("=====================================\r\n");
  printf("  AUTOMATIC WIPER - RECEIVER         \r\n");
  printf("  CAN → Wiper Speed Controller       \r\n");
  printf("=====================================\r\n");
  printf("Servo parked at center. Waiting...\r\n");
  /* USER CODE END 2 */
  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    // ── Handle new CAN message ────────────────────────────────
    uint8_t localFlag = 0;
    __disable_irq();
    if (rxFlag == 1) { rxFlag = 0; localFlag = 1; }
    __enable_irq();

    if (localFlag == 1)
    {
      uint8_t newMode   = RxData[0];
      uint8_t rainPct   = RxData[1];
      uint16_t adcVal   = ((uint16_t)RxData[2] << 8) | RxData[3];

      printf("\r\n=== WIPER MODE CHANGE ===\r\n");
      printf("  Rain     : %d%%\r\n",   rainPct);
      printf("  ADC      : %d\r\n",     adcVal);
      printf("  Mode     : %s → %s\r\n", GetModeName(wiperMode),
                                          GetModeName(newMode));

      wiperMode = newMode;

      if (wiperMode == 0)
      {
        // ── OFF: park wipers ──────────────────────────────────
        wiperActive   = 0;
        intermitPhase = 0;
        Servo_Park();
        printf("  Wipers PARKED\r\n");
      }
      else
      {
        // ── Active mode: start/continue sweeping ──────────────
        wiperActive    = 1;
        intermitPhase  = 0;   // start sweeping immediately
        sweepLastTick  = HAL_GetTick();
        intermitLastTick = HAL_GetTick();
        printf("  Wipers ACTIVE - %s\r\n", GetModeName(wiperMode));
        printf("  Sweep delay: %d ms/step\r\n", sweepDelay[wiperMode]);
      }

      // ── Send ACK ─────────────────────────────────────────────
      HAL_Delay(50);
      TxHeader.StdId              = 0x200;
      TxHeader.ExtId              = 0x00;
      TxHeader.RTR                = CAN_RTR_DATA;
      TxHeader.IDE                = CAN_ID_STD;
      TxHeader.DLC                = 2;
      TxHeader.TransmitGlobalTime = DISABLE;
      TxData[0] = wiperMode;
      TxData[1] = sweepDelay[wiperMode] / 10;

      uint8_t retries = 3;
      HAL_StatusTypeDef txStatus = HAL_ERROR;
      while (retries-- > 0 && txStatus != HAL_OK)
      {
        txStatus = HAL_CAN_AddTxMessage(&hcan1, &TxHeader, TxData, &TxMailbox);
        if (txStatus != HAL_OK) { HAL_CAN_ResetError(&hcan1); HAL_Delay(10); }
      }
      if (txStatus == HAL_OK)
        printf("  ACK sent to transmitter\r\n");
    }

    // ── Non-blocking wiper sweep engine ──────────────────────
    if (wiperActive && wiperMode > 0)
    {
      uint32_t now = HAL_GetTick();

      // ── Handle intermittent pause ─────────────────────────
      if (wiperMode == 1 && intermitPhase == 1)
      {
        // In pause phase — wait for pause duration then restart
        if (now - intermitLastTick >= intermitPause[wiperMode])
        {
          intermitPhase = 0;          // resume sweeping
          sweepAngle    = 0;          // start from 0 deg
          sweepDirection = 1;
          sweepLastTick = now;
          printf("Wiper sweep starting\r\n");
        }
        // else: still paused, do nothing
      }
      else
      {
        // ── Active sweep phase ──────────────────────────────
        if (now - sweepLastTick >= sweepDelay[wiperMode])
        {
          sweepLastTick = now;
          sweepAngle   += sweepDirection * 2;   // 2 degrees per step

          // ── Clamp and reverse at endpoints ───────────────
          if (sweepAngle >= 180)
          {
            sweepAngle    = 180;
            sweepDirection = -1;
          }
          else if (sweepAngle <= 0)
          {
            sweepAngle    = 0;
            sweepDirection = 1;

            // ── For intermittent: after one full sweep → pause
            if (wiperMode == 1)
            {
              intermitPhase    = 1;
              intermitLastTick = now;
              Servo_Park();           // park during pause
              printf("Wiper paused (%d ms)\r\n", intermitPause[wiperMode]);
            }
          }

          if (intermitPhase == 0)
            Servo_SetAngle((uint8_t)sweepAngle);
        }
      }
    }

    // ── Print live wiper status every 2 seconds ───────────────
    static uint32_t lastStatusPrint = 0;
    if (HAL_GetTick() - lastStatusPrint >= 2000 && wiperActive)
    {
      lastStatusPrint = HAL_GetTick();
      printf("Wiper: mode=%s angle=%d deg dir=%s\r\n",
             GetModeName(wiperMode),
             sweepAngle,
             sweepDirection > 0 ? "→" : "←");
    }

    HAL_Delay(1);   // 1ms loop — keeps timing accurate

  /* USER CODE END WHILE */
  /* USER CODE BEGIN 3 */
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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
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
}

/**
  * @brief CAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN1_Init(void)
{

  /* USER CODE BEGIN CAN1_Init 0 */

  /* USER CODE END CAN1_Init 0 */

  /* USER CODE BEGIN CAN1_Init 1 */

  /* USER CODE END CAN1_Init 1 */
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 7;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_9TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_2TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = ENABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = ENABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN1_Init 2 */

  /* USER CODE END CAN1_Init 2 */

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
  htim2.Init.Prescaler = 83;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 19999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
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
  sConfigOC.Pulse = 1500;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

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
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LD2_Pin */
  GPIO_InitStruct.Pin = LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
  // ── Read frame out of FIFO immediately in ISR ─────────────
  if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &RxHeader, RxData) == HAL_OK)
  {
    rxCounter++;
    rxFlag = 1;   // signal main loop to process and print
    HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
    // NOTE: Do NOT call printf here inside ISR
    //       Set flag only, handle in while(1) above
  }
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
  while (1)
  {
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
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
