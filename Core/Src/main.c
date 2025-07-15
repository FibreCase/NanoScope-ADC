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
#include "gpio.h"
#include "tim.h"
#include "usart.h"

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
#define ADC_BUFFER_ENDER_SIZE 3 // ADC buffer ender size

#define SERIAL_RX_IDLE 1
#define SERIAL_RX_HEADER 2
#define SERIAL_RX_ID 3
#define SERIAL_RX_DATA 4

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
uint16_t adc_send_buf[2][ADC_BUFFER_SIZE + 2] = { 0 };
uint16_t* adc_read_pointer = adc_send_buf[0];
uint16_t* adc_write_pointer = adc_send_buf[1];
bool adc_busy_flag = false;
bool uart_tx_busy_flag = false;

bool sample_rate_flag = false; // 采样率切换标志
bool is_high_sample_rate = false; // 是否为高采样率

static uint8_t serial_fsm_state = SERIAL_RX_IDLE;
static uint8_t serial_rx_id = 0;
static uint8_t serial_rx_data_index = 0;
static uint8_t serial_rx_data[4];
static uint8_t serial_rx_buffer[64]; // DMA接收缓冲区

static bool is_triggered = false; // 是否使用触发模式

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

    // 启动UART1 DMA接收
    HAL_UART_Receive_DMA(&huart1, serial_rx_buffer, sizeof(serial_rx_buffer));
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
    RCC_OscInitTypeDef RCC_OscInitStruct = { 0 };
    RCC_ClkInitTypeDef RCC_ClkInitStruct = { 0 };
    RCC_PeriphCLKInitTypeDef PeriphClkInit = { 0 };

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
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
        Error_Handler();
    }

    /** Initializes the CPU, AHB and APB buses clocks
     */
    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
        | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK) {
        Error_Handler();
    }
    PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
    PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK) {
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

        HAL_TIM_Base_Stop(&htim3); // 停止定时器3，防止重复触发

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
        // serial_send_head[2] = 0x02;
        // serial_send_head[3] = 0x03;
        // serial_send_head[4] = 0x04;
        // serial_send_head[5] = 0x05;
        // serial_send_head[6] = 0x06;
        // serial_send_head[7] = 0x07;
        // serial_send_head[8] = 0x08;
        // serial_send_head[9] = 0x09;

        // 添加ADC数据结束标志
        ((uint8_t*)adc_read_pointer)[ADC_BUFFER_SIZE * 2 + ADC_BUFFER_ENDER_SIZE - 3] = 0xDE; // 高字节
        ((uint8_t*)adc_read_pointer)[ADC_BUFFER_SIZE * 2 + ADC_BUFFER_ENDER_SIZE - 2] = 0xAD; // 高字节
        ((uint8_t*)adc_read_pointer)[ADC_BUFFER_SIZE * 2 + ADC_BUFFER_ENDER_SIZE - 1] = 0xEF; // 低字节

        // ((uint8_t*)adc_read_pointer)[0] = 0x10;
        // ((uint8_t*)adc_read_pointer)[1] = 0x11;
        // ((uint8_t*)adc_read_pointer)[2] = 0x12;
        // ((uint8_t*)adc_read_pointer)[3] = 0x13;

        HAL_UART_Transmit(&huart1, (uint8_t*)serial_send_head, FREQ_BUFFER_SIZE * 4 + 2, HAL_MAX_DELAY);
        HAL_UART_Transmit_DMA(&huart1, (uint8_t*)adc_read_pointer, ADC_BUFFER_SIZE * 2 + ADC_BUFFER_ENDER_SIZE); // 发送ADC数据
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
            sample_rate_flag = false; // 重置采样率切换标志
            if (is_high_sample_rate) {
                // 设置为高采样率
                TIM3->ARR = 4 - 1;
            } else {
                // 设置为低采样率
                TIM3->ARR = 8 - 1;
            }
        }

        // 启动ADC采样
        __HAL_TIM_SET_COUNTER(&htim3, 0); // 重置定时器3计数器
        HAL_TIM_Base_Start(&htim3); // 启动定时器3，触发ADC采样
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
}

/**
 * @brief USART1中断服务函数（需在stm32f1xx_it.c中调用HAL_UART_IRQHandler(&huart1)前调用本函数）
 *        处理IDLE中断，自动送数据到状态机
 */
void USART1_IDLE_Callback(void)
{
    // 检查IDLE标志
    if (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_IDLE)) {
        __HAL_UART_CLEAR_IDLEFLAG(&huart1);
        // 获取DMA已接收数据长度
        uint16_t len = sizeof(serial_rx_buffer) - __HAL_DMA_GET_COUNTER(huart1.hdmarx);
        for (uint16_t i = 0; i < len; i++) {
            serial_fsm(serial_rx_buffer[i]);
        }
        // 重新启动DMA接收
        HAL_UART_Receive_DMA(&huart1, serial_rx_buffer, sizeof(serial_rx_buffer));
    }
}

#define STM32_CMD_SET_SR 0x01
#define STM32_CMD_SET_TRIG 0x02

void serial_rx_callback(uint8_t id, uint8_t* data)
{
    switch (id) {
    case STM32_CMD_SET_SR:
        if (data[0] == 0x00) {
            // 设置采样率为125kHz
            is_high_sample_rate = false;
            sample_rate_flag = true; // 设置采样率切换标志
        } else if (data[0] == 0x01) {
            // 设置采样率为250kHz
            is_high_sample_rate = true;
            sample_rate_flag = true; // 设置采样率切换标志
        }
        break;
    case STM32_CMD_SET_TRIG:
        if (data[0] == 0x00) {
            // 禁用触发模式
            is_triggered = false;
            // HAL_TIM_Base_Stop_IT(&htim4); // 停止定时器3
        } else if (data[0] == 0x01) {
            // 启用触发模式
            is_triggered = true;
            // HAL_TIM_Base_Start_IT(&htim4); // 启动定时器3
        }
        break;

    default:
        break;
    }
}

void serial_fsm(uint8_t recv_data)
{
    switch (serial_fsm_state) {
    case SERIAL_RX_IDLE:
        if (recv_data == 0xFA) {
            serial_fsm_state = SERIAL_RX_HEADER;
        }
        break;
    case SERIAL_RX_HEADER:
        if (recv_data == 0xFE) {
            serial_fsm_state = SERIAL_RX_ID;
        } else {
            serial_fsm_state = SERIAL_RX_IDLE;
        }
        break;
    case SERIAL_RX_ID:
        serial_rx_id = recv_data;
        serial_rx_data_index = 0;
        serial_fsm_state = SERIAL_RX_DATA;
        break;
    case SERIAL_RX_DATA:
        serial_rx_data[serial_rx_data_index++] = recv_data;
        if (serial_rx_data_index >= 4) {
            serial_rx_callback(serial_rx_id, serial_rx_data);
            serial_fsm_state = SERIAL_RX_IDLE; // 重置状态机
            serial_rx_data_index = 0; // 重置索引
        }
        break;

    default:
        // 未知状态，重置状态机
        serial_fsm_state = SERIAL_RX_IDLE;
        serial_rx_data_index = 0; // 重置索引
        break;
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

#ifdef USE_FULL_ASSERT
/**
 * @brief  Reports the name of the source file and the source line number
 *         where the assert_param error has occurred.
 * @param  file: pointer to the source file name
 * @param  line: assert_param error line source number
 * @retval None
 */
void assert_failed(uint8_t* file, uint32_t line)
{
    /* USER CODE BEGIN 6 */
    /* User can add his own implementation to report the file name and line number,
       ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
    /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
