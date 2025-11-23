/**
 ******************************************************************************
 * @file    motor_driver.c
 * @brief   A4950 电机驱动库源文件
 * @author  感受生活
 * @date    2025-07-7
 ******************************************************************************
 * @attention
 *
 * 本库专为A4950ELJTR-T电机驱动芯片设计
 * 支持双电机独立控制，实现A4950的快慢衰减模式
 *
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/
#include "bsp_motor.h"
#include "usart.h"
#include "pid.h"
#include "bsp_encoder.h"
#include <stdio.h>
#include <string.h>

/* Private typedef -----------------------------------------------------------*/

/* Private define ------------------------------------------------------------*/

/* Private macro -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/
// 外部电机实体声明 (在freertos.c中定义)
extern Motor_t left_motor;
extern Motor_t right_motor;

/* Private function prototypes -----------------------------------------------*/
static uint32_t Speed_To_PWM(int8_t speed);
static int8_t Motor_ValidateParams(Motor_t *motor);

/* Exported functions --------------------------------------------------------*/


/**
 * @brief 创建电机实体
 */
int8_t Motor_Create(Motor_t *motor,
                    TIM_HandleTypeDef *htim,
                    uint32_t channel,
                    GPIO_TypeDef *dir_port,
                    uint16_t dir_pin,
                    uint8_t reverse)
{
    // 参数检查
    if (motor == NULL || htim == NULL || dir_port == NULL)
    {
        return -1;
    }

    // 检查通道有效性
    if (channel != TIM_CHANNEL_1 && channel != TIM_CHANNEL_2 &&
        channel != TIM_CHANNEL_3 && channel != TIM_CHANNEL_4)
    {
        return -1;
    }

    // 初始化硬件配置
    motor->hw.htim = htim;
    motor->hw.channel = channel;
    motor->hw.dir_port = dir_port;
    motor->hw.dir_pin = dir_pin;

    // 初始化电机状态
    motor->speed = 0;
    motor->state = MOTOR_STATE_STOP;
    motor->enable = 1;
    motor->reverse = reverse;

    // 启动对应的PWM通道
    HAL_TIM_PWM_Start(motor->hw.htim, motor->hw.channel);
    
    // 设置初始状态：停止（DIR=0, PWM=0）
    HAL_GPIO_WritePin(motor->hw.dir_port, motor->hw.dir_pin, GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(motor->hw.htim, motor->hw.channel, 0);

    return 0;
}

/**
 * @brief 设置电机速度
 */
int8_t Motor_SetSpeed(Motor_t *motor, int8_t speed)
{
    // 参数检查
    if (Motor_ValidateParams(motor) != 0)
    {
        return -1;
    }

    // 速度范围检查
    if (speed < -100 || speed > 100)
    {
        return -1;
    }

    // 检查电机是否使能
    if (!motor->enable)
    {
        return -1;
    }

    // 保存速度值
    motor->speed = speed;

    // 处理停止
    if (speed == 0)
    {
        // A4950停止逻辑：DIR=0, PWM=0
        HAL_GPIO_WritePin(motor->hw.dir_port, motor->hw.dir_pin, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(motor->hw.htim, motor->hw.channel, 0);
        motor->state = MOTOR_STATE_STOP;
        return 0;
    }

    // A4950标准控制逻辑：
    // 正数：DIR=0, PWM=速度值
    // 负数：DIR=1, PWM=100+负数值
    // reverse参数：反装电机需要将速度取反
    
    int32_t actual_speed = motor->reverse ? -speed : speed;  // 反装电机速度取反
    uint32_t pwm_value;
    uint8_t dir_level;
    
    if (actual_speed < 0) 
	{
        // 负数（反转）
        dir_level = 1;
        pwm_value = Speed_To_PWM(100+actual_speed);  // actual_speed是负数
        motor->state = MOTOR_STATE_BACKWARD;
    } 
    else 
    {
        // 正数（正转）
        dir_level = 0;
        pwm_value = Speed_To_PWM(actual_speed);
        motor->state = MOTOR_STATE_FORWARD;
    }
    
    // 设置DIR引脚
    HAL_GPIO_WritePin(motor->hw.dir_port, motor->hw.dir_pin, 
                     dir_level ? GPIO_PIN_SET : GPIO_PIN_RESET);

    // 设置PWM占空比
    __HAL_TIM_SET_COMPARE(motor->hw.htim, motor->hw.channel, pwm_value);

    return 0;
}

/**
 * @brief 停止电机
 */
int8_t Motor_Stop(Motor_t *motor)
{
    // 参数检查
    if (Motor_ValidateParams(motor) != 0)
    {
        return -1;
    }

    // A4950停止逻辑：DIR=0, PWM=0
    HAL_GPIO_WritePin(motor->hw.dir_port, motor->hw.dir_pin, GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(motor->hw.htim, motor->hw.channel, 0);

    // 更新状态
    motor->speed = 0;
    motor->state = MOTOR_STATE_STOP;

    return 0;
}

/**
 * @brief 获取电机状态
 */
MotorState_t Motor_GetState(Motor_t *motor)
{
    // 参数检查
    if (Motor_ValidateParams(motor) != 0)
    {
        return MOTOR_STATE_ERROR;
    }

    return motor->state;
}

/**
 * @brief 使能/失能电机
 */
int8_t Motor_Enable(Motor_t *motor, uint8_t enable)
{
    // 参数检查
    if (Motor_ValidateParams(motor) != 0)
    {
        return -1;
    }

    motor->enable = enable;

    // 如果失能，立即停止电机
    if (!enable)
    {
        // A4950停止逻辑：DIR=0, PWM=0
        HAL_GPIO_WritePin(motor->hw.dir_port, motor->hw.dir_pin, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(motor->hw.htim, motor->hw.channel, 0);
        motor->speed = 0;
        motor->state = MOTOR_STATE_STOP;
    }

    return 0;
}

/* Private functions ---------------------------------------------------------*/

/**
 * @brief 将速度值转换为PWM比较值
 * @param speed: 速度值 (-100 到 +100)
 * @retval PWM比较值 (0 到 MOTOR_PWM_PERIOD)
 */
static uint32_t Speed_To_PWM(int8_t speed)
{
    uint8_t abs_speed;

    // 获取速度绝对值
    if (speed < 0)
    {
        abs_speed = (uint8_t)(-speed);
    }
    else
    {
        abs_speed = (uint8_t)speed;
    }

    // 如果速度为0，直接返回0
    if (abs_speed == 0)
    {
        return 0;
    }

    // 转换为PWM值：速度百分比 * PWM周期
    uint32_t pwm_value = (uint32_t)abs_speed * MOTOR_PWM_PERIOD / 100;

    // PWM阈值提升逻辑：如果计算出的PWM小于阈值，提升到阈值
    if (pwm_value > 0 && pwm_value < MOTOR_MIN_PWM_THRESHOLD)
    {
        pwm_value = MOTOR_MIN_PWM_THRESHOLD;
    }

    // 确保不超过最大值
    if (pwm_value > MOTOR_PWM_PERIOD)
    {
        pwm_value = MOTOR_PWM_PERIOD;
    }

    return pwm_value;
}

/**
 * @brief 验证电机参数有效性
 * @param motor: 电机实体指针
 * @retval 0: 有效, -1: 无效
 */
static int8_t Motor_ValidateParams(Motor_t *motor)
{
    if (motor == NULL ||
        motor->hw.htim == NULL ||
        motor->hw.dir_port == NULL)
    {
        return -1;
    }

    return 0;
}

/**
 * @brief 设置电机速度（带调试信息）
 */
int8_t Motor_SetSpeed_Debug(Motor_t *motor, int8_t speed)
{
    // 参数检查
    if (Motor_ValidateParams(motor) != 0)
    {
        printf("Motor parameter validation failed!\r\n");
        return -1;
    }

    // 速度范围检查
    if (speed < -100 || speed > 100)
    {
        printf("Speed out of range: %d\r\n", speed);
        return -1;
    }

    // 检查电机是否使能
    if (!motor->enable)
    {
        printf("Motor is disabled!\r\n");
        return -1;
    }

    // 保存速度值
    motor->speed = speed;

    // 处理停止
    if (speed == 0)
    {
        HAL_GPIO_WritePin(motor->hw.dir_port, motor->hw.dir_pin, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(motor->hw.htim, motor->hw.channel, 0);
        motor->state = MOTOR_STATE_STOP;
        printf("Motor STOP: DIR=0, PWM=0\r\n");
        return 0;
    }

    int32_t actual_speed = motor->reverse ? -speed : speed;
    uint32_t pwm_value;
    uint8_t dir_level;
    
    if (actual_speed < 0) 
    {
        // 负数（反转）
        dir_level = 1;
        pwm_value = Speed_To_PWM(100 + actual_speed);
        motor->state = MOTOR_STATE_BACKWARD;
        printf("Motor BACKWARD: speed=%d, actual=%d, DIR=1, PWM=%u\r\n", 
               speed, actual_speed, pwm_value);
    } 
    else 
    {
        // 正数（正转）
        dir_level = 0;
        pwm_value = Speed_To_PWM(actual_speed);
        motor->state = MOTOR_STATE_FORWARD;
        printf("Motor FORWARD: speed=%d, actual=%d, DIR=0, PWM=%u\r\n", 
               speed, actual_speed, pwm_value);
    }
    
    // 设置DIR引脚
    HAL_GPIO_WritePin(motor->hw.dir_port, motor->hw.dir_pin, 
                     dir_level ? GPIO_PIN_SET : GPIO_PIN_RESET);

    // 设置PWM占空比
    __HAL_TIM_SET_COMPARE(motor->hw.htim, motor->hw.channel, pwm_value);

    // 验证设置是否生效
    GPIO_PinState current_dir = HAL_GPIO_ReadPin(motor->hw.dir_port, motor->hw.dir_pin);
    printf("DIR pin actual state: %d\r\n", current_dir);

    return 0;
}

/**
 * @brief 双轮PID定速控制函数
 * @param left_target_speed: 左轮目标速度 (cm/s)
 * @param right_target_speed: 右轮目标速度 (cm/s)
 */
void Motor_set_speed(float left_target_speed, float right_target_speed)
{
    // PID参数: Kp=5.0, Ki=0.01, Kd=0.0
    const float PID_PARAMS[3] = {8.0f, 0.10f, 0.0f};
    
    // 左右轮各自的PID控制器
    static pid_type_def left_motor_pid;
    static pid_type_def right_motor_pid;
    static uint8_t pid_initialized = 0;
    
    // 初始化PID控制器（仅执行一次）
    if (!pid_initialized) {
        PID_init(&left_motor_pid, PID_DELTA, PID_PARAMS, 100.0f, 50.0f);
        PID_init(&right_motor_pid, PID_DELTA, PID_PARAMS, 100.0f, 50.0f);
        pid_initialized = 1;
    }
    
    // 获取当前实际速度 (使用编码器数据)
    float left_current_speed = Encoder_GetLeftSpeed_CmPerSec();
    float right_current_speed = Encoder_GetRightSpeed_CmPerSec();
    
    // PID计算，输出电机控制量
    float left_output = PID_calc(&left_motor_pid, left_target_speed, left_current_speed);
    float right_output = PID_calc(&right_motor_pid, right_target_speed, right_current_speed);
    
    // 限制输出范围 [-100, 100]
    if (left_output > 100.0f) left_output = 100.0f;
    if (left_output < -100.0f) left_output = -100.0f;
    if (right_output > 100.0f) right_output = 100.0f;
    if (right_output < -100.0f) right_output = -100.0f;
    
    // 设置电机 PWM 输出
    Motor_SetSpeed(&left_motor, (int8_t)left_output);
    Motor_SetSpeed(&right_motor, (int8_t)right_output);
}

/**
 * @brief 更高级的双轮PID定速控制函数（带参数调节）
 * @param left_target: 左轮目标速度 (cm/s)
 * @param right_target: 右轮目标速度 (cm/s)
 * @param kp, ki, kd: PID参数
 */
void Motor_set_speed_advanced(float left_target, float right_target, float kp, float ki, float kd)
{
    // 动态PID参数
    const float PID_PARAMS[3] = {kp, ki, kd};
    
    // 静态PID控制器
    static pid_type_def left_pid, right_pid;
    static uint8_t advanced_init = 0;
    static float last_kp = 0, last_ki = 0, last_kd = 0;
    
    // 初始化或参数变化时重新初始化
    if (!advanced_init || last_kp != kp || last_ki != ki || last_kd != kd) {
        PID_init(&left_pid, PID_POSITION, PID_PARAMS, 100.0f, 50.0f);
        PID_init(&right_pid, PID_POSITION, PID_PARAMS, 100.0f, 50.0f);
        last_kp = kp; last_ki = ki; last_kd = kd;
        advanced_init = 1;
    }
    
    // 获取实际速度
    float left_actual = Encoder_GetLeftSpeed_CmPerSec();
    float right_actual = Encoder_GetRightSpeed_CmPerSec();
    
    // PID计算
    float left_pwm = PID_calc(&left_pid, left_target, left_actual);
    float right_pwm = PID_calc(&right_pid, right_target, right_actual);
    
    // 输出限幅
    left_pwm = (left_pwm > 100) ? 100 : (left_pwm < -100) ? -100 : left_pwm;
    right_pwm = (right_pwm > 100) ? 100 : (right_pwm < -100) ? -100 : right_pwm;
    
    // 设置电机
    Motor_SetSpeed(&left_motor, (int8_t)left_pwm);
    Motor_SetSpeed(&right_motor, (int8_t)right_pwm);
}

/**
 * @brief 停止双轮PID控制
 */
void Motor_stop_pid_control(void)
{
    Motor_SetSpeed(&left_motor, 0);
    Motor_SetSpeed(&right_motor, 0);
}