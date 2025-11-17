/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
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
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stream_buffer.h"  
#include "usart.h"
#include "string.h"
#include "dma.h"
#include "stdlib.h"
#include "stdarg.h"
#include "string.h"
#include "stdio.h"
#include "bsp_encoder.h"
#include "bsp_motor.h"
#include "bno080.h"
#include "i2c.h"
// 外部变量声明
extern DMA_HandleTypeDef hdma_usart1_rx;
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
int my_printf(UART_HandleTypeDef *huart, const char *format, ...);
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
// 串口接收缓冲区
#define UART_RX_BUFFER_SIZE 256
uint8_t uart_rx_buffer[UART_RX_BUFFER_SIZE];
Motor_t right_motor;
Motor_t left_motor; 

// FreeRTOS流缓冲区
#define STREAM_BUFFER_SIZE 512
#define STREAM_TRIGGER_LEVEL 1
StreamBufferHandle_t uart_stream_buffer = NULL;

uint8_t stream_buffer_storage[STREAM_BUFFER_SIZE + 1];
StaticStreamBuffer_t stream_buffer_struct;

// 发送缓冲区
uint8_t uart_tx_buffer[UART_RX_BUFFER_SIZE];
/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for motor_task */
osThreadId_t motor_taskHandle;
const osThreadAttr_t motor_task_attributes = {
  .name = "motor_task",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for my_uart_task */
osThreadId_t my_uart_taskHandle;
const osThreadAttr_t my_uart_task_attributes = {
  .name = "my_uart_task",
  .stack_size = 1052 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for my_encoder_task */
osThreadId_t my_encoder_taskHandle;
const osThreadAttr_t my_encoder_task_attributes = {
  .name = "my_encoder_task",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for my_bno080_task */
osThreadId_t my_bno080_taskHandle;
const osThreadAttr_t my_bno080_task_attributes = {
  .name = "my_bno080_task",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityLow,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
void Start_motor_task(void *argument);
void Start_uart_task(void *argument);
void Start_encoder_task(void *argument);
void Start_bno080_task(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */
  // 初始化编码器
  Encoder_Init();

  // 创建并初始化电机

  Motor_Create(&left_motor, &htim1, TIM_CHANNEL_2, GPIOE, GPIO_PIN_9, 1); 

  
  Motor_Create(&right_motor, &htim1, TIM_CHANNEL_4, GPIOE, GPIO_PIN_13, 0);

  
  // 创建静态流缓冲区
  uart_stream_buffer = xStreamBufferCreateStatic(STREAM_BUFFER_SIZE,
                                               STREAM_TRIGGER_LEVEL,
                                               stream_buffer_storage,
                                               &stream_buffer_struct);
  
  if(uart_stream_buffer == NULL)
  {
    my_printf(&huart1, "Stream buffer creation failed!\r\n");
    Error_Handler();
  }
  
  // 使用HAL库的DMA接收函数，自动处理空闲中断
  if(HAL_UARTEx_ReceiveToIdle_DMA(&huart1, uart_rx_buffer, UART_RX_BUFFER_SIZE) != HAL_OK)
  {
    my_printf(&huart1, "UART DMA initialization failed!\r\n");
    Error_Handler();
  }
  // 禁用半传输中断（可选）
  __HAL_DMA_DISABLE_IT(&hdma_usart1_rx, DMA_IT_HT);
  
  // 系统启动信息
  my_printf(&huart1, "=== ROS Car System Started ===\r\n");
  my_printf(&huart1, "All systems initialized successfully!\r\n");
  my_printf(&huart1, "===============================\r\n");
  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of motor_task */
  motor_taskHandle = osThreadNew(Start_motor_task, NULL, &motor_task_attributes);

  /* creation of my_uart_task */
  my_uart_taskHandle = osThreadNew(Start_uart_task, NULL, &my_uart_task_attributes);

  /* creation of my_encoder_task */
  my_encoder_taskHandle = osThreadNew(Start_encoder_task, NULL, &my_encoder_task_attributes);

  /* creation of my_bno080_task */
  my_bno080_taskHandle = osThreadNew(Start_bno080_task, NULL, &my_bno080_task_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  osDelay(2000); // 等待其他任务启动
  
  uint32_t status_print_time = 0;
  const uint32_t STATUS_PRINT_INTERVAL = 10000; // 每10秒打印一次系统状态
  
  my_printf(&huart1, "=== Default Task Started ===\r\n");
  
  /* Infinite loop */
  for(;;)
  {
    uint32_t current_time = HAL_GetTick();
    
    // 每10秒打印一次系统状态
    if(current_time - status_print_time >= STATUS_PRINT_INTERVAL)
    {
      status_print_time = current_time;
      
      my_printf(&huart1, "\r\n=== System Status ===\r\n");
      my_printf(&huart1, "Uptime: %lu seconds\r\n", current_time / 1000);
      my_printf(&huart1, "Free Heap: %u bytes\r\n", xPortGetFreeHeapSize());
      my_printf(&huart1, "All tasks running normally\r\n");
      my_printf(&huart1, "====================\r\n\r\n");
    }
    
    osDelay(1000); // 1秒延时
  }
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_Start_motor_task */
/**
* @brief Function implementing the motor_task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Start_motor_task */
void Start_motor_task(void *argument)
{
  /* USER CODE BEGIN Start_motor_task */

  /* Infinite loop */
  for(;;)
  {

    Motor_SetSpeed(&left_motor, 100);
    Motor_SetSpeed(&right_motor, 100);
       
    osDelay(100);
  }
  /* USER CODE END Start_motor_task */
}

/* USER CODE BEGIN Header_Start_uart_task */
/**
* @brief Function implementing the my_uart_task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Start_uart_task */
void Start_uart_task(void *argument)
{
  /* USER CODE BEGIN Start_uart_task */
  size_t received_bytes;
  
  /* Infinite loop */
  for(;;)
  {
    // 从流缓冲区读取数据，最多等待50ms
    received_bytes = xStreamBufferReceive(uart_stream_buffer,
                                        uart_tx_buffer,
                                        UART_RX_BUFFER_SIZE,
                                        pdMS_TO_TICKS(50));
    
    if(received_bytes > 0)
    {
      // 回显接收到的数据
      HAL_UART_Transmit(&huart1, uart_tx_buffer, received_bytes, 1000);
      
      // 清空发送缓冲区
      memset(uart_tx_buffer, 0, received_bytes);
    }
    
    // 给其他任务让出时间片
    osDelay(1);
  }
  /* USER CODE END Start_uart_task */
}

/* USER CODE BEGIN Header_Start_encoder_task */
/**
* @brief Function implementing the my_encoder_task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Start_encoder_task */
void Start_encoder_task(void *argument)
{
  /* USER CODE BEGIN Start_encoder_task */
  osDelay(1000); // 等待系统稳定
  
  uint32_t print_time = 0;
  const uint32_t UPDATE_INTERVAL = 10;   // 10ms更新间隔
  const uint32_t PRINT_INTERVAL = 500;   // 500ms打印间隔
  
  my_printf(&huart1, "=== Encoder Task Started ===\r\n");
  
  /* Infinite loop */
  for(;;)
  {
    uint32_t current_time = HAL_GetTick();
    
    // 方法1：每10ms更新编码器数据
    Encoder_Update();
    
    /* 每500ms打印一次编码器数据 */
    if (current_time - print_time >= PRINT_INTERVAL) {
      print_time = current_time;
      
      // 使用宏定义读取编码器数据
      int32_t left_pos = GET_LEFT_COUNT();
      int32_t right_pos = GET_RIGHT_COUNT();
      int16_t left_speed = GET_LEFT_SPEED();
      int16_t right_speed = GET_RIGHT_SPEED();
      
      // 打印编码器信息
      my_printf(&huart1, "=== Encoder Data ===\r\n");
      my_printf(&huart1, "Time: %lu ms\r\n", current_time);
      my_printf(&huart1, "Left  -> Pos: %ld, Speed: %d\r\n", left_pos, left_speed);
      my_printf(&huart1, "Right -> Pos: %ld, Speed: %d\r\n", right_pos, right_speed);
      my_printf(&huart1, "-------------------\r\n");
    }
    
    // 精确的10ms延时
    osDelay(pdMS_TO_TICKS(UPDATE_INTERVAL));
  }
  /* USER CODE END Start_encoder_task */
}

/* USER CODE BEGIN Header_Start_bno080_task */
/**
* @brief Function implementing the my_bno080_task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Start_bno080_task */
void Start_bno080_task(void *argument)
{
  /* USER CODE BEGIN Start_bno080_task */
  // 初始化BNO080
  BNO080_t bno080;
  
  my_printf(&huart1, "=== BNO080 Task Started ===\r\n");
  
  // 初始化BNO080传感器
  if (BNO080_Init(&bno080, &hi2c1, BNO080_I2C_ADDRESS) != HAL_OK) {
    my_printf(&huart1, "[ERROR] BNO080 initialization failed!\r\n");
    vTaskSuspend(NULL); // 挂起任务
  }
  
  my_printf(&huart1, "[INFO] BNO080 initialized successfully!\r\n");
  
  // 等待传感器稳定
  osDelay(500);
  
  // 使能传感器报告 (100ms间隔)
  BNO080_EnableReport(&bno080, SENSOR_REPORTID_ACCELEROMETER, 100000);
  BNO080_EnableReport(&bno080, SENSOR_REPORTID_GYROSCOPE, 100000);
  BNO080_EnableReport(&bno080, SENSOR_REPORTID_MAGNETIC_FIELD, 100000);
  BNO080_EnableReport(&bno080, SENSOR_REPORTID_ROTATION_VECTOR, 100000);
  BNO080_EnableReport(&bno080, SENSOR_REPORTID_LINEAR_ACCELERATION, 100000);
  BNO080_EnableReport(&bno080, SENSOR_REPORTID_GRAVITY, 100000);
  
  my_printf(&huart1, "[INFO] BNO080 sensor reports enabled\r\n");
  
  uint32_t last_print = 0;
  
  /* Infinite loop */
  for(;;)
  {
    // 检查是否有数据可用
    if (BNO080_DataAvailable(&bno080)) {
      // 读取并解析数据
      if (BNO080_ReadData(&bno080) == HAL_OK) {
        // 每500ms打印一次传感器数据
        if (HAL_GetTick() - last_print >= 500) {
          my_printf(&huart1, "\r\n=== BNO080 Sensor Data ===\r\n");
          my_printf(&huart1, "Accel: X=%.3f, Y=%.3f, Z=%.3f m/s²\r\n", 
                   bno080.accel.x, bno080.accel.y, bno080.accel.z);
          my_printf(&huart1, "Gyro:  X=%.3f, Y=%.3f, Z=%.3f rad/s\r\n", 
                   bno080.gyro.x, bno080.gyro.y, bno080.gyro.z);
          my_printf(&huart1, "Mag:   X=%.1f, Y=%.1f, Z=%.1f uT\r\n", 
                   bno080.mag.x, bno080.mag.y, bno080.mag.z);
          my_printf(&huart1, "Quat:  W=%.3f, X=%.3f, Y=%.3f, Z=%.3f\r\n", 
                   bno080.quat.w, bno080.quat.x, bno080.quat.y, bno080.quat.z);
          my_printf(&huart1, "============================\r\n");
          
          last_print = HAL_GetTick();
        }
      }
    }
    
    osDelay(10); // 10ms延时，100Hz检查频率
  }
  /* USER CODE END Start_bno080_task */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

// HAL库空闲中断回调函数
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
  if(huart->Instance == USART1)
  {
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    
    // 将接收到的数据放入流缓冲区
    xStreamBufferSendFromISR(uart_stream_buffer,
                           uart_rx_buffer,
                           Size,
                           &xHigherPriorityTaskWoken);
    
    // 重新启动DMA接收
    HAL_UARTEx_ReceiveToIdle_DMA(&huart1, uart_rx_buffer, UART_RX_BUFFER_SIZE);
    __HAL_DMA_DISABLE_IT(&hdma_usart1_rx, DMA_IT_HT);
    
    // 如果有更高优先级的任务被唤醒，进行任务切换
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
  }
}

int my_printf(UART_HandleTypeDef *huart, const char *format, ...)
{
	char buffer[512];
	va_list arg;
	int len;
	
	// 初始化可变参数列表
	va_start(arg, format);
	len = vsnprintf(buffer, sizeof(buffer), format, arg);
	va_end(arg);
	HAL_UART_Transmit(huart, (uint8_t *)buffer, (uint16_t)len, 0xFF);
	return len;
}
/* USER CODE END Application */

