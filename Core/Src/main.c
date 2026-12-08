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
#include "can.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct {
    uint16_t ecd;           // 转子单圈编码器�?�，0�?8191
    int16_t  speed_rpm;     // 转子转�?�，rpm
    int16_t  real_current;  // 实际转矩电流的协议原始�??
    float real_current_handle;  // 滤波后的实际转矩电流
    uint8_t  temperature;   // 电机温度，℃
} MotorMeasure;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
volatile uint32_t can_rx_count = 0;
volatile uint32_t can_rx_id = 0;
volatile uint8_t can_rx_data[8] = {0};
volatile MotorMeasure motor1_measure;
volatile float filter_alpha = 0.10f;
volatile int16_t current_cmd = 0;   // 最近成功提交给 CAN 发送邮箱的指令
volatile uint8_t motor_enable = 0;  // 上电先发零，实机确认反馈后再改为 1
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void CAN1_Filter_Init(void)
{
    CAN_FilterTypeDef filter = {0};
    uint16_t filter_id = 0x201U << 5;

    filter.FilterBank = 0;
    filter.SlaveStartFilterBank = 14;

    filter.FilterMode = CAN_FILTERMODE_IDLIST;
    filter.FilterScale = CAN_FILTERSCALE_16BIT;

    filter.FilterIdHigh     = filter_id;
    filter.FilterIdLow      = filter_id;
    filter.FilterMaskIdHigh = filter_id;
    filter.FilterMaskIdLow  = filter_id;

    filter.FilterFIFOAssignment = CAN_FILTER_FIFO1;
    filter.FilterActivation = ENABLE;

    if (HAL_CAN_ConfigFilter(&hcan1, &filter) != HAL_OK)
    {
        Error_Handler();
    }
}
void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rx_header;
    uint8_t data[8];

    if (hcan->Instance != CAN1) {
        return;
    }

    while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO1) > 0U) {
        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO1,
                                 &rx_header, data) != HAL_OK) {
            return;
        }

        if (rx_header.IDE != CAN_ID_STD || rx_header.RTR != CAN_RTR_DATA ||
            rx_header.StdId != 0x201U || rx_header.DLC != 8U) {
            continue;
        }

        can_rx_id = rx_header.StdId;
        for (uint32_t i = 0; i < 8U; i++) {
            can_rx_data[i] = data[i];
        }
        motor1_measure.ecd          = ((uint16_t)data[0] << 8) | data[1];
        motor1_measure.speed_rpm    = (int16_t)(((uint16_t)data[2] << 8) | data[3]);
        motor1_measure.real_current = (int16_t)(((uint16_t)data[4] << 8) | data[5]);
        motor1_measure.temperature  = data[6];
float sample = (float)motor1_measure.real_current;
if (can_rx_count == 0U) {
    motor1_measure.real_current_handle = sample;
} else {
    motor1_measure.real_current_handle +=
        filter_alpha * (sample - motor1_measure.real_current_handle);
}

can_rx_count++;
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
  MX_CAN1_Init();
  /* USER CODE BEGIN 2 */
CAN1_Filter_Init();

if (HAL_CAN_Start(&hcan1) != HAL_OK)
{
    Error_Handler();
}

if (HAL_CAN_ActivateNotification(&hcan1,
                                 CAN_IT_RX_FIFO1_MSG_PENDING) != HAL_OK)
{
    Error_Handler();
}
CAN_TxHeaderTypeDef tx_header = {0};
uint8_t tx_data[8] = {0};
uint32_t tx_mailbox;

tx_header.StdId = 0x200;          // C 板给 1～4 号电调发指令
tx_header.IDE   = CAN_ID_STD;     // 标准帧
tx_header.RTR   = CAN_RTR_DATA;   // 数据帧
tx_header.DLC   = 8;              // 数据区固定为 8 字节
float phase = 0.0f;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    int16_t command = 0;

if (motor_enable != 0U && can_rx_count > 0U) {
    command = (int16_t)(1000.0f * sinf(phase));
    phase += 0.02f * 3.14159265f;
    if (phase >= 2.0f * 3.14159265f) {
        phase -= 2.0f * 3.14159265f;
    }
} else {
    phase = 0.0f;
}

if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) > 0U) {
    uint16_t raw = (uint16_t)command;
    tx_data[0] = (uint8_t)(raw >> 8);
    tx_data[1] = (uint8_t)(raw & 0xFFU);

    if (HAL_CAN_AddTxMessage(&hcan1, &tx_header,
                             tx_data, &tx_mailbox) != HAL_OK) {
        Error_Handler();
    }
    current_cmd = command;
}

HAL_Delay(10);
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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 12;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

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

#ifdef  USE_FULL_ASSERT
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
