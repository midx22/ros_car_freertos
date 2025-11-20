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
#include "math.h"
#include "bsp_encoder.h"
#include "bsp_motor.h"
#include "mpu6050.h"
#include "pid.h"
// 外部变量声明
extern DMA_HandleTypeDef hdma_usart1_rx;
extern DMA_HandleTypeDef hdma_uart5_rx;  // 添加UART5 DMA声明
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
int my_printf(UART_HandleTypeDef *huart, const char *format, ...);

// MPU6050 相关函数声明
uint8_t Get_DMP_Data(MPU6050_DMP_Data_t *data);
uint8_t Get_Vehicle_Angle(float *pitch, float *roll, float *yaw);
uint8_t Is_Vehicle_Tilted(float threshold);
void MPU6050_Convert_GyroData(MPU6050_DMP_Data_t *data);
void MPU6050_Convert_GyroData(MPU6050_DMP_Data_t *data);

// 速度控制函数声明 (已移动到bsp_motor.h)
void Test_Motor_Direction(void);

// 电机测试函数声明
void Motor_Test_Sequence(void);
void Motor_Test_Step_Handler(uint32_t current_time);
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
// 串口接收缓冲区
#define UART_RX_BUFFER_SIZE 256
uint8_t uart_rx_buffer[UART_RX_BUFFER_SIZE];
uint8_t uart5_rx_buffer[UART_RX_BUFFER_SIZE];  // 添加UART5接收缓冲区

// 电机实体
Motor_t left_motor;
Motor_t right_motor;

// 目标速度控制变量
static volatile float target_left_speed = 0.0f;  // 左轮目标速度 (cm/s)
static volatile float target_right_speed = 0.0f; // 右轮目标速度 (cm/s)
static volatile uint8_t speed_update_flag = 0;   // 速度更新标志


// MPU6050 数据结构
MPU6050_DMP_Data_t mpu6050_data;
static uint8_t mpu6050_init_success = 0;

// 角速度数据处理相关变量
static float gyro_x_dps = 0.0f;  // X轴角速度 (度/秒)
static float gyro_y_dps = 0.0f;  // Y轴角速度 (度/秒)
static float gyro_z_dps = 0.0f;  // Z轴角速度 (度/秒)

// FreeRTOS流缓冲区
#define STREAM_BUFFER_SIZE 512
#define STREAM_TRIGGER_LEVEL 1
StreamBufferHandle_t xUart1StreamBuffer = NULL;
StreamBufferHandle_t xUart5StreamBuffer = NULL;  // 添加UART5流缓冲区

uint8_t stream_buffer_storage[STREAM_BUFFER_SIZE + 1];
StaticStreamBuffer_t stream_buffer_struct;

// 添加UART5流缓冲区存储
uint8_t uart5_stream_buffer_storage[STREAM_BUFFER_SIZE + 1];
StaticStreamBuffer_t uart5_stream_buffer_struct;

// 发送缓冲区
uint8_t uart_tx_buffer[UART_RX_BUFFER_SIZE];
uint8_t uart5_tx_buffer[UART_RX_BUFFER_SIZE];  // 添加UART5发送缓冲区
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
  .priority = (osPriority_t) osPriorityRealtime,
};
/* Definitions for my_uart_task */
osThreadId_t my_uart_taskHandle;
const osThreadAttr_t my_uart_task_attributes = {
  .name = "my_uart_task",
  .stack_size = 560 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for my_encoder_task */
osThreadId_t my_encoder_taskHandle;
const osThreadAttr_t my_encoder_task_attributes = {
  .name = "my_encoder_task",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for my_mpu6050_task */
osThreadId_t my_mpu6050_taskHandle;
const osThreadAttr_t my_mpu6050_task_attributes = {
  .name = "my_mpu6050_task",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for mymy_blue_tooth */
osThreadId_t mymy_blue_toothHandle;
const osThreadAttr_t mymy_blue_tooth_attributes = {
  .name = "mymy_blue_tooth",
  .stack_size = 560 * 4,
  .priority = (osPriority_t) osPriorityRealtime1,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
void Start_motor_task(void *argument);
void Start_uart_task(void *argument);
void Start_encoder_task(void *argument);
void Start_mpu6050_task(void *argument);
void Start_blue_tooth(void *argument);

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
  // 创建并初始化电机 - 使用PWM通道控制

  // 初始化A4950驱动硬件
  Motor_Create(&left_motor, &htim1, TIM_CHANNEL_2, GPIOE, GPIO_PIN_9, 1); 
  Motor_Create(&right_motor, &htim1, TIM_CHANNEL_4, GPIOE, GPIO_PIN_13, 0);
  
  // 创建静态流缓冲区 - USART1
  xUart1StreamBuffer = xStreamBufferCreateStatic(STREAM_BUFFER_SIZE,
                                               STREAM_TRIGGER_LEVEL,
                                               stream_buffer_storage,
                                               &stream_buffer_struct);
  
  if(xUart1StreamBuffer == NULL)
  {
    my_printf(&huart1, "USART1 Stream buffer creation failed!\r\n");
    Error_Handler();
  }
  
  // 创建静态流缓冲区 - UART5
  xUart5StreamBuffer = xStreamBufferCreateStatic(STREAM_BUFFER_SIZE,
                                                STREAM_TRIGGER_LEVEL,
                                                uart5_stream_buffer_storage,
                                                &uart5_stream_buffer_struct);
  
  if(xUart5StreamBuffer == NULL)
  {
    my_printf(&huart1, "UART5 Stream buffer creation failed!\r\n");
    Error_Handler();
  }
  
  // 初始化 UART DMA 接收
  UART_DMA_Init();
  
  // 禁用半传输中断（可选）
  __HAL_DMA_DISABLE_IT(&hdma_usart1_rx, DMA_IT_HT);
  __HAL_DMA_DISABLE_IT(&hdma_uart5_rx, DMA_IT_HT);
  
  // 系统启动信息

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

  /* creation of my_mpu6050_task */
  my_mpu6050_taskHandle = osThreadNew(Start_mpu6050_task, NULL, &my_mpu6050_task_attributes);

  /* creation of mymy_blue_tooth */
  mymy_blue_toothHandle = osThreadNew(Start_blue_tooth, NULL, &mymy_blue_tooth_attributes);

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
  osDelay(1500); // 等待编码器任务稳定
   



  /* Infinite loop */
  for(;;)
  {


    // 每20ms执行一次PID控制循环

      // 更新编码器数据
      Encoder_Update();
      
      // 执行PID控制（使用目标速度）
      Motor_set_speed(target_left_speed, target_right_speed);
      



    osDelay(5); // 5ms基础延时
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
    received_bytes = xStreamBufferReceive(xUart1StreamBuffer,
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
  const uint32_t PRINT_INTERVAL = 100;   // 500ms打印间隔



  /* Infinite loop */
  for(;;)
  {
    uint32_t current_time = HAL_GetTick();
    
    // 每10ms更新编码器数据
    Encoder_Update();
    
    // 更新机器人位姿 (使用MPU6050的yaw角)
    float mpu_yaw_rad = mpu6050_data.yaw * M_PI / 180.0f;  // 转换为弧度
    Robot_UpdatePose(mpu_yaw_rad); 
    
    /* 每500ms打印一次完整数据 */
    if (current_time - print_time >= PRINT_INTERVAL) {
      print_time = current_time;		
      
      // 获取机器人位姿数据
      RobotPose_t* pose = Robot_GetPose();
      

      my_printf(&huart1, "  Left:  %.2f cm/s = %.3f m/s\r\n", 
                Encoder_GetLeftSpeed_CmPerSec(), 
                Encoder_GetLeftSpeed_MPerSec());
      my_printf(&huart1, "  Right: %.2f cm/s = %.3f m/s\r\n", 
                Encoder_GetRightSpeed_CmPerSec(), 
                Encoder_GetRightSpeed_MPerSec());

      // 机器人位姿
      my_printf(&huart1, "Robot Pose:\r\n");
      my_printf(&huart1, "  Position: X=%.3f m, Y=%.3f m\r\n", 
                pose->x, pose->y);
      

    }
    
    // 精确的10ms延时
    osDelay(10);
  }
  /* USER CODE END Start_encoder_task */
}

/* USER CODE BEGIN Header_Start_mpu6050_task */
/**
* @brief Function implementing the my_mpu6050_task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Start_mpu6050_task */
void Start_mpu6050_task(void *argument)
{
  /* USER CODE BEGIN Start_mpu6050_task */
  osDelay(2000); // 等待系统稳定


  // 循环尝试初始化DMP，直到成功
  MPU6050_DMP_Init();
      
  osDelay(12000);

  mpu6050_init_success = 1;


  /* Infinite loop */
  for(;;)
  {
    
    if (mpu6050_init_success) {
      // 尝试从DMP获取数据
      if (MPU6050_DMP_GetData(&mpu6050_data) == 0) {
        // 转换角速度数据
        MPU6050_Convert_GyroData(&mpu6050_data);
        
        // 每1秒打印一次传感器数据
        static uint32_t last_print_time = 0;
        uint32_t current_time = HAL_GetTick();
        if (current_time - last_print_time >= 10) {
          last_print_time = current_time;
//          
//          my_printf(&huart1, "Pitch: %.2f, Roll: %.2f, Yaw: %.2f\r\n", 
//                    mpu6050_data.pitch, mpu6050_data.roll, mpu6050_data.yaw);
//          my_printf(&huart1, "  Gyro X: %7.2f °/s\r\n", gyro_x_dps);
//          my_printf(&huart1, "  Gyro Y: %7.2f °/s\r\n", gyro_y_dps);
//          my_printf(&huart1, "  Gyro Z: %7.2f °/s\r\n", gyro_z_dps);
        }
      }
    }
    
    
    // 精确延时
    osDelay(10);
  }
  /* USER CODE END Start_mpu6050_task */
}

/* USER CODE BEGIN Header_Start_blue_tooth */
/**
* @brief Function implementing the mymy_blue_tooth thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Start_blue_tooth */
void Start_blue_tooth(void *argument)
{
  /* USER CODE BEGIN Start_blue_tooth */
  osDelay(1000); // 等待系统稳定
  
  size_t received_bytes;

  /* Infinite loop */
  for(;;)
  {
    // 从 UART5 流缓冲区读取数据，最多等待 10ms
    received_bytes = xStreamBufferReceive(xUart5StreamBuffer,
                                        uart5_tx_buffer,
                                        UART_RX_BUFFER_SIZE,
                                        pdMS_TO_TICKS(10));
    
    if(received_bytes > 0)
    {
      // 在 USART1 上输出接收到的数据
      HAL_UART_Transmit(&huart1, uart5_tx_buffer, received_bytes, 1000);
      my_printf(&huart1, "\r\n");
      
      if(received_bytes >= 1)
      {
        char command = uart5_tx_buffer[0];
        
        // 设置目标速度 (不直接调用PID函数)
        switch(command)
        {
          case 'G':  // 前进
                target_left_speed = 5.0f;
                target_right_speed = 5.0f;
                
                
            break;
            
          case 'K':  // 后退
                target_left_speed = -5.0f;
                target_right_speed = -5.0f;
               
            break;
            
          case 'H':  // 左转 - 差速转向
                target_left_speed = -5.0f;
                target_right_speed = 5.0f;
              
            break;
            
          case 'J':  // 右转 - 差速转向
                target_left_speed = 5.0f;
                target_right_speed = -5.0f;

              
            break;
            
          case 'I':  // 停止
                target_left_speed = 0.0f;
                target_right_speed = 0.0f;

            break;
            
         

        }
      }
      
      // 清空缓冲区
      memset(uart5_tx_buffer, 0, received_bytes);
    }
    

    
    osDelay(5); // 5ms基础延时
  }
  /* USER CODE END Start_blue_tooth */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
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

/**
 * @brief 角速度原始数据转换为度/秒
 * @param data MPU6050 DMP数据结构体指针
 */
void MPU6050_Convert_GyroData(MPU6050_DMP_Data_t *data)
{
    // MPU6050陀螺仪的灵敏度取决于配置
    // 假设使用±250°/s满量程，16位分辨率
    // 灵敏度 = 250*2 / 65536 = 0.007629 度/s per LSB
    // 但实际上通常使用 131 LSB/(°/s) 对于±250°/s范围
    
    const float GYRO_SENSITIVITY = 131.0f;  // LSB per 度/秒 (±250°/s 范围)
    
    // 转换为度/秒
    gyro_x_dps = (float)data->gyro_x / GYRO_SENSITIVITY;
    gyro_y_dps = (float)data->gyro_y / GYRO_SENSITIVITY;
    gyro_z_dps = (float)data->gyro_z / GYRO_SENSITIVITY;
}

/* USER CODE END Application */

