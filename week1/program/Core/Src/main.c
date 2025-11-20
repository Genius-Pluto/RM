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
#include "can.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include "HW_can.hpp"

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

/* USER CODE BEGIN PV */

typedef struct {
    uint32_t tick;
    float value;
} UartCommData;

typedef struct {
    uint32_t tick;       // 与串口一致的运行刻
    float value1;        // 与串口一致的 sin(tick/1000) 值
    uint8_t value2;      // 8位无符号整数
    bool flag1;          // 布尔标志1
    bool flag2;          // 布尔标志2
    bool flag3;          // 布尔标志3
    bool flag4;          // 布尔标志4
} CANCommData;

// 串口相关变量
UartCommData uart_decoded_data = {0};  
uint8_t rx_temp_buf[1];  
uint8_t rx_data_idx = 0; 
uint32_t tick = 0;
uint8_t uart_data_rx[9];
uint8_t uart_data_tx[9];
uint8_t RxState=0;

// CAN 相关变量
CANCommData can_tx_data;       // 待发送的CAN数据
uint8_t can_tx_buf[8];  // CAN发送缓冲区（8字节）
extern CANCommData can_decoded_data; //接受后解码得到的数据

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
// 定义数据结构体（用于解包后存储）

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
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_CAN_Init();
  /* USER CODE BEGIN 2 */

  // 1. 启动定时器3（1ms中断，更新 tick）
  HAL_TIM_Base_Start_IT(&htim3);

  // 2. 启动 UART2 DMA 接收（串口接收）
  HAL_UART_Receive_DMA(&huart2, rx_temp_buf, 1);

  // 3. CAN 初始化（调用 HW_can.cpp 中的滤波器配置）
  CanFilter_Init(&hcan);  // 配置CAN滤波器，仅接收目标ID
  if (HAL_CAN_Start(&hcan) != HAL_OK)  // 启动 CAN 外设
  {
    Error_Handler();
  }
  // 使能 CAN FIFO0 接收中断（触发 HW_can.cpp 中的回调）
  if (HAL_CAN_ActivateNotification(&hcan, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
  {
    Error_Handler();
  }

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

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
}

/* USER CODE BEGIN 4 */

void uart_encode(void) 
  {
    // 填充串口帧头（0xAA, 0xBB, 0xCC）
    uart_data_tx[0] = 0xAA;
    uart_data_tx[1] = 0xBB;
    uart_data_tx[2] = 0xCC;

    // 拆分 tick（32位，大端）
    uart_data_tx[3] = (tick >> 24) & 0xFF;
    uart_data_tx[4] = (tick >> 16) & 0xFF;
    uart_data_tx[5] = (tick >> 8)  & 0xFF;
    uart_data_tx[6] =  tick        & 0xFF;

    // 计算 value 并拆分（16位，大端）
    float value = sin((float)tick / 1000.0f);
    int16_t scaled_value = (int16_t)(value * 30000.0f);
    uart_data_tx[7] = (scaled_value >> 8) & 0xFF;
    uart_data_tx[8] =  scaled_value        & 0xFF;

  }

void uart_decode(void)
{
    // 解析 tick（32位，大端）
    uart_decoded_data.tick = 
        ((uint32_t)uart_data_rx[3] << 24) |
        ((uint32_t)uart_data_rx[4] << 16) |
        ((uint32_t)uart_data_rx[5] << 8)  |
        (uint32_t)uart_data_rx[6];

    // 解析 value（还原为 float）
    int16_t scaled_value = 
        ((int16_t)uart_data_rx[7] << 8) |
        (int16_t)uart_data_rx[8];
    uart_decoded_data.value = (float)scaled_value / 30000.0f;
}


void can_encode(CANCommData *data, uint8_t *buf) 
{
  // 1. 编码 tick（4字节，大端，与串口一致）
  buf[0] = (data->tick >> 24) & 0xFF;  // [31:24]
  buf[1] = (data->tick >> 16) & 0xFF;  // [23:16]
  buf[2] = (data->tick >> 8)  & 0xFF;  // [15:8]
  buf[3] =  data->tick        & 0xFF;  // [7:0]

  // 2. 编码 value1（2字节，大端，与串口 value 缩放逻辑一致）
  int16_t scaled_value1 = (int16_t)(data->value1 * 30000.0f);
  buf[4] = (scaled_value1 >> 8) & 0xFF;  // 高8位
  buf[5] =  scaled_value1        & 0xFF;  // 低8位

  // 3. 编码 value2（1字节）
  buf[6] = data->value2;

  // 4. 编码 flag1~flag4（打包到 1 字节的低4位）
  buf[7] = 0x00;  // 初始化
  buf[7] |= (data->flag1 ? 0x01 : 0x00);  // bit0 = flag1
  buf[7] |= (data->flag2 ? 0x02 : 0x00);  // bit1 = flag2
  buf[7] |= (data->flag3 ? 0x04 : 0x00);  // bit2 = flag3
  buf[7] |= (data->flag4 ? 0x08 : 0x00);  // bit3 = flag4
}


void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim == &htim3)  // 定时器3（1ms中断）
  {
    tick++;
    uart_encode();  // 更新串口发送数据

    // 1. 每 100ms 通过 UART1 发送数据（原有功能）
    if (tick % 100 == 0)
    {
      HAL_UART_Transmit_DMA(&huart1, uart_data_tx, 9);
    }

    // 2. 每 1000ms 翻转 LED
    if (tick % 1000 == 0)
    {
      HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
    }

    // 3. 每 100ms 通过 CAN 发送数据
    if (tick % 100 == 0)
    {
      // 更新 CAN 发送数据（与串口 tick 同步）
      can_tx_data.tick = tick;
      can_tx_data.value1 = sin((float)tick / 1000.0f);
      can_tx_data.value2 = (uint8_t)(tick % 256);        // 不知道写啥乱配的
      can_tx_data.flag1 = (tick % 2 == 0);               // 不知道写啥乱配的
      can_tx_data.flag2 = (tick % 3 == 0);
      can_tx_data.flag3 = (tick % 4 == 0);
      can_tx_data.flag4 = (tick % 5 == 0);

      // 编码 CAN 数据到缓冲区
      can_encode(&can_tx_data, can_tx_buf);

      // 调用 HW_can.cpp 中的发送函数（ID=0x100，长度=8字节）
      CAN_Send_Msg(&hcan, can_tx_buf, 0x100, 8);
    }
  }
}


  void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
  {
    if (huart == &huart2)
    {
        HAL_UART_Receive_DMA(&huart2, rx_temp_buf, 1);

        switch (RxState)
        {
            case 0:  // 等待帧头 0xAA
                if (rx_temp_buf[0] == 0xAA)
                {
                    uart_data_rx[0] = rx_temp_buf[0];  
                    RxState = 1;
                    rx_data_idx = 1;  
                }
                break;

            case 1:  // 等待帧头 0xBB
                if (rx_temp_buf[0] == 0xBB)
                {
                    uart_data_rx[1] = rx_temp_buf[0];  
                    RxState = 2;
                    rx_data_idx = 2;
                }
                else
                {
                    RxState = 0;  // 帧头错误，重置
                }
                break;

            case 2:  // 等待帧头 0xCC
                if (rx_temp_buf[0] == 0xCC)
                {
                    uart_data_rx[2] = rx_temp_buf[0];  
                    RxState = 3;
                    rx_data_idx = 3;
                }
                else
                {
                    RxState = 0;  // 帧头错误，重置
                }
                break;

            case 3:  // 接收有效数据
                uart_data_rx[rx_data_idx++] = rx_temp_buf[0];
                if (rx_data_idx >= 9)  // 9字节全部接收完成
                {
                    uart_decode();  // 调用解包函数
                    RxState = 0;  // 重置状态机
                    rx_data_idx = 0;
                }
                break;

            default:  //异常状态，重置
                RxState = 0;
                rx_data_idx = 0;
                break;
        }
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
