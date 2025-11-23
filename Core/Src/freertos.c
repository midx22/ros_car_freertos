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

// ROS指令处理函数
int8_t Parse_ROS_Command(uint8_t *buffer, uint16_t length);
void ROS_Twist_To_WheelSpeed(float linear_x, float angular_z, float *left_speed_cms, float *right_speed_cms);
void Process_ROS_Command(void);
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

// ROS里程计数据结构
typedef struct {
    uint32_t timestamp;       // 时间戳 (ms)
    float position_x;         // X位置 (m)
    float position_y;         // Y位置 (m)
    float orientation_theta;  // 航向角 (rad)
    float linear_velocity;    // 线速度 (m/s)
    float angular_velocity;   // 角速度 (rad/s)
    float left_wheel_vel;     // 左轮速度 (m/s)
    float right_wheel_vel;    // 右轮速度 (m/s)
} ROSOdometry_t;

static ROSOdometry_t ros_odom_data;

// ROS指令数据结构
typedef struct {
    float linear_x;   // 线速度 (m/s)
    float angular_z;  // 角速度 (rad/s)
    uint8_t updated;  // 新指令标志
} ROS_Cmd_t;

static volatile ROS_Cmd_t ros_cmd = {0};
static volatile uint32_t last_cmd_time = 0;


// MPU6050 数据结构
MPU6050_DMP_Data_t mpu6050_data;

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
  
  /* Infinite loop */
  for(;;)
  {
    // 系统监控任务(无输出)
    osDelay(5000); // 5秒延时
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
   
  uint32_t last_time = HAL_GetTick();
  const uint32_t CONTROL_INTERVAL = 4;   // 4ms控制周期 (200Hz)

  /* Infinite loop */
  for(;;)
  {
    uint32_t current_time = HAL_GetTick();

    // 每20ms执行一次PID控制循环
    if (current_time - last_time >= CONTROL_INTERVAL) {
      last_time = current_time;
      
      // 更新编码器数据
      Encoder_Update();
      
      // 执行PID控制（使用目标速度）
     
    }
    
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
  osDelay(3000); // 等待其他传感器初始化完成
  
  size_t received_bytes;
  uint32_t last_odom_time = 0;
  const uint32_t ODOM_INTERVAL = 20; // 20Hz发送里程计数据
  const uint32_t CMD_TIMEOUT = 1000; // 1000ms指令超时
  
  /* Infinite loop */
  for(;;)
  {
    uint32_t current_time = HAL_GetTick();
    
    // 处理接收到的ROS指令
    received_bytes = xStreamBufferReceive(xUart1StreamBuffer,
                                        uart_tx_buffer,
                                        UART_RX_BUFFER_SIZE,
                                        pdMS_TO_TICKS(5));
    
    if(received_bytes > 0)
    {
      // 解析ROS指令
      if (Parse_ROS_Command(uart_tx_buffer, received_bytes) == 0) {
        last_cmd_time = current_time;  // 记录指令时间
        Process_ROS_Command();         // 处理速度指令
      }
      memset(uart_tx_buffer, 0, received_bytes);
    }
    
    // 指令超时检查 - 1秒无指令自动停止
    if (current_time - last_cmd_time > CMD_TIMEOUT) {
      target_left_speed = 0.0f;
      target_right_speed = 0.0f;
      speed_update_flag = 1;
    }
    
    // 定期发送ROS里程计数据
    if(current_time - last_odom_time >= ODOM_INTERVAL)
    {
      last_odom_time = current_time;
      
      // 获取机器人位姿数据
      RobotPose_t* pose = Robot_GetPose();
      
      // 更新里程计数据
      ros_odom_data.position_x = pose->x;
      ros_odom_data.position_y = pose->y;
      ros_odom_data.orientation_theta = pose->theta;
      ros_odom_data.linear_velocity = pose->vx;
      ros_odom_data.angular_velocity = pose->omega;

      // 发送CSV格式数据
      my_printf(&huart1, "%.4f,%.4f,%.4f,%.4f,%.4f\r\n",
                ros_odom_data.position_x,
                ros_odom_data.position_y,
                ros_odom_data.orientation_theta,
                ros_odom_data.linear_velocity,
                ros_odom_data.angular_velocity);
    }
    
    osDelay(5); // 5ms延时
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

  /* Infinite loop */
  for(;;)
  {
    // 每10ms更新编码器数据
    Encoder_Update();
    
    // 更新机器人位姿 (使用MPU6050的yaw角)
    float mpu_yaw_rad = mpu6050_data.yaw * M_PI / 180.0f;  // 转换为弧度
    Robot_UpdatePose(mpu_yaw_rad);
    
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

  // 初始化DMP
  MPU6050_DMP_Init();


  /* Infinite loop */
  for(;;)
  {

      // 从 DMP 获取数据
      if (MPU6050_DMP_GetData(&mpu6050_data) == 0) {
        // 转换角速度数据
        MPU6050_Convert_GyroData(&mpu6050_data);
      }
    
    
    // 10ms延时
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
      if(received_bytes >= 1)
      {
        char command = uart5_tx_buffer[0];
        
        // 设置目标速度 (不输出调试信息)
        switch(command)
        {
          case 'G':  // 前进
                target_left_speed = 10.0f;
                target_right_speed = 10.0f;
                speed_update_flag = 1;
            break;
            
          case 'K':  // 后退
                target_left_speed = -10.0f;
                target_right_speed = -10.0f;
                speed_update_flag = 1;
            break;
            
          case 'H':  // 左转
                target_left_speed = 10.0f;
                target_right_speed = -10.0f;
                speed_update_flag = 1;
            break;
            
          case 'J':  // 右转
                target_left_speed = -10.0f;
                target_right_speed = 10.0f;
                speed_update_flag = 1;
            break;
            
          case 'I':  // 停止
                target_left_speed = 0.0f;
                target_right_speed = 0.0f;
                speed_update_flag = 1;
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

/**
 * @brief 解析ROS速度指令
 * @param buffer: 接收到的数据缓冲区
 * @param length: 数据长度
 * @return 0: 解析成功, -1: 解析失败
 */
int8_t Parse_ROS_Command(uint8_t *buffer, uint16_t length)
{
    // 确保字符串结尾
    if (length >= 127) return -1;
    buffer[length] = '\0';
    
    // 检查是否为CMD格式
    if (strncmp((char*)buffer, "CMD,", 4) == 0) {
        float linear_x, angular_z;
        
        // 解析 CMD,linear_x,angular_z
        int parsed = sscanf((char*)buffer + 4, "%f,%f", &linear_x, &angular_z);
        
        if (parsed == 2) {
            // 速度范围检查 (安全限制)
            if (linear_x >= -2.0f && linear_x <= 2.0f &&    // 线速度限制 ±2m/s
                angular_z >= -5.0f && angular_z <= 5.0f) {   // 角速度限制 ±5rad/s
                
                ros_cmd.linear_x = -linear_x;  // 修复前进后退方向
                ros_cmd.angular_z = -angular_z; // 转向方向保持不变
                ros_cmd.updated = 1;
                
                return 0;  // 解析成功
            }
        }
    }
    
    return -1;  // 解析失败
}

/**
 * @brief 将ROS Twist指令转换为差速轮速度
 * @param linear_x: 线速度 (m/s)
 * @param angular_z: 角速度 (rad/s)
 * @param left_speed_cms: 输出左轮速度 (cm/s)
 * @param right_speed_cms: 输出右轮速度 (cm/s)
 */
void ROS_Twist_To_WheelSpeed(float linear_x, float angular_z, 
                             float *left_speed_cms, float *right_speed_cms)
{
    // Differential drive kinematics
    float wheel_base_half = WHEEL_BASE_M / 2.0f;  // Use existing define from bsp_encoder.h
    
    // Calculate wheel speeds (m/s)
    float left_speed_ms = linear_x - (angular_z * wheel_base_half);
    float right_speed_ms = linear_x + (angular_z * wheel_base_half);
    
    // Convert to cm/s for motor PID functions
    *left_speed_cms = left_speed_ms * 100.0f;   // m/s -> cm/s
    *right_speed_cms = right_speed_ms * 100.0f; // m/s -> cm/s
}

/**
 * @brief 处理ROS指令并更新电机目标速度
 */
void Process_ROS_Command(void)
{
    if (!ros_cmd.updated) return;
    
    // 转换为轮速
    float left_target_cms, right_target_cms;
    ROS_Twist_To_WheelSpeed(ros_cmd.linear_x, ros_cmd.angular_z, 
                           &left_target_cms, &right_target_cms);
    
    // 更新目标速度变量
    target_left_speed = left_target_cms;
    target_right_speed = right_target_cms;
    speed_update_flag = 1;
    
    // 清除更新标志
    ros_cmd.updated = 0;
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

