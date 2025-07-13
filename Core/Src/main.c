/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2025 STMicroelectronics.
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
#include "adc.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdbool.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define ADC_BUFFER_SIZE 4000 // ADC buffer size
#define FREQ_BUFFER_SIZE 2 // Frequency buffer size

#define ESP32_STATUS_INIT 0xA0
#define ESP32_STATUS_OK 0xA1

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

uint16_t header = 0xFEFF;
uint8_t freq_count = 0;
uint32_t freq_buf[FREQ_BUFFER_SIZE] = { 0 };
uint32_t freq_send_buf[FREQ_BUFFER_SIZE] = { 0 };
uint16_t adc_send_buf[2][ADC_BUFFER_SIZE] = { 0 };
uint16_t* adc_read_pointer = adc_send_buf[0];
uint16_t* adc_write_pointer = adc_send_buf[1];
bool adc_busy_flag = false;
bool adc_start_flag = false; // ADC采样开始标志
uint8_t esp32_status = 0xA0; // ESP32状态字节
bool sample_rate_flag = false; // 采样率切换标志
GPIO_PinState sample_rate_pin_state = GPIO_PIN_RESET;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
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
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  MX_TIM4_Init();
  MX_TIM2_Init();
  MX_TIM1_Init();
  /* USER CODE BEGIN 2 */

    // 校准ADC
    HAL_ADCEx_Calibration_Start(&hadc1);

    HAL_Delay(2000);

    HAL_TIM_Base_Start(&htim1); // Start timer for frequency measurement
    HAL_TIM_Base_Start(&htim2); // Start timer for frequency measurement
    HAL_TIM_Base_Start(&htim3); // Start timer for ADC trigger

    // HAL_UART_Receive_DMA(&huart1, &esp32_status, 1); // Start UART DMA reception
    // 等待ESP32状态字节后才能启动
    HAL_TIM_Base_Start_IT(&htim4); // Start timer for ADC sampling

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
    while (1) {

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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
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

/* USER CODE BEGIN 4 */

/**
 * @brief  ADC 转换完成回调函数
 */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc)
{
    if (hadc->Instance == ADC1) {

        // 交换读写指针
        uint16_t* temp = adc_read_pointer;
        adc_read_pointer = adc_write_pointer;
        adc_write_pointer = temp;

        // 添加数据头和频率信息
        uint8_t serial_send_head[FREQ_BUFFER_SIZE * 4 + 2];
        serial_send_head[0] = 0xFF; // 低字节
        serial_send_head[1] = 0xFE; // 高字节
        for (int i = 0; i < FREQ_BUFFER_SIZE; i++) {
            serial_send_head[2 + i * 4] = freq_send_buf[i] & 0xFF; // 低字节
            serial_send_head[3 + i * 4] = (freq_send_buf[i] >> 8) & 0xFF; // 高字节
            serial_send_head[4 + i * 4] = (freq_send_buf[i] >> 16) & 0xFF; // 高字节
            serial_send_head[5 + i * 4] = (freq_send_buf[i] >> 24) & 0xFF; // 高字节
        }

        HAL_UART_Transmit(&huart1, (uint8_t*)serial_send_head, FREQ_BUFFER_SIZE * 4 + 2, HAL_MAX_DELAY);
        HAL_UART_Transmit_DMA(&huart1, (uint8_t*)adc_read_pointer, ADC_BUFFER_SIZE * sizeof(uint16_t));
        adc_busy_flag = false; // 重置忙标志
    }
}

/**
 * @brief  定时器4中断回调函数（每100ms一次 - 10hz）
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef* htim)
{
    if (htim->Instance == TIM4 && !adc_busy_flag) {
        // 检查采样率切换标志
        if (sample_rate_flag) {
            sample_rate_flag = false;
            GPIO_PinState current_state = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15);
            if (sample_rate_pin_state == current_state) {
                return;
            }
            sample_rate_pin_state = current_state;
            if (sample_rate_pin_state == GPIO_PIN_RESET) {
                // 设置TIM3的ARR寄存器为8-1 - 125khz采样率
                TIM3->ARR = 8 - 1;
            } else {
                // 设置TIM3的ARR寄存器为4-1 - 250khz采样率
                TIM3->ARR = 4 - 1;
            }
        }

        // 启动ADC采样
        HAL_ADC_Start_DMA(&hadc1, adc_write_pointer, ADC_BUFFER_SIZE);
        adc_busy_flag = true;

        // 计算频率
        freq_buf[0] += __HAL_TIM_GET_COUNTER(&htim1);
        freq_buf[1] += __HAL_TIM_GET_COUNTER(&htim2);
        __HAL_TIM_SET_COUNTER(&htim1, 0);
        __HAL_TIM_SET_COUNTER(&htim2, 0);
        if (++freq_count >= 10) {
            freq_send_buf[0] = freq_buf[1];
            freq_send_buf[1] = freq_buf[0];
            freq_buf[0] = 0;
            freq_buf[1] = 0;
            freq_count = 0;
        }
    }
}

/**
 * @brief GPIO中断回调函数
 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == GPIO_PIN_15) {
        sample_rate_flag = true;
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
    while (1) {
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
