/**
 ******************************************************************************
 * @file    bsp_motor.h
 * @brief   A4950 电机驱动库头文件
 * @author  感受生活
 * @date    2025-07-7
 ******************************************************************************
 * @attention
 * 
 * 本库专为A4950ELJTR-T电机驱动芯片设计
 * 支持双电机独立控制，实现快慢衰减模式的方向控制
 * 
 ******************************************************************************
 */

#ifndef __bsp_motor_H__
#define __bsp_motor_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "tim.h"
#include "gpio.h"
#include "pid.h"

/* Exported types ------------------------------------------------------------*/

/**
 * @brief 电机状态枚举
 */
typedef enum {
    MOTOR_STATE_STOP = 0,     // 停止
    MOTOR_STATE_FORWARD,      // 正转
    MOTOR_STATE_BACKWARD,     // 反转
    MOTOR_STATE_ERROR         // 错误
} MotorState_t;

/**
 * @brief 电机硬件配置结构体
 */
typedef struct {
    TIM_HandleTypeDef* htim;        // PWM定时器句柄
    uint32_t channel;               // PWM通道
    GPIO_TypeDef* dir_port;         // 方向控制GPIO端口
    uint16_t dir_pin;               // 方向控制GPIO引脚
} MotorHW_t;

/**
 * @brief 电机驱动实体结构体
 */
typedef struct {
    MotorHW_t hw;                   // 硬件配置
    int8_t speed;                   // 当前速度 (-100 到 +100)
    MotorState_t state;             // 当前状态
    uint8_t enable;                 // 使能标志
    uint8_t reverse;                // 电机安装方向 (0-正装, 1-反装)
} Motor_t;

/* Exported constants --------------------------------------------------------*/
#define MOTOR_SPEED_MAX         100      // 最大速度
#define MOTOR_SPEED_MIN         -100     // 最小速度
#define MOTOR_PWM_PERIOD        8399     // PWM周期 (ARR值，与TIM1->ARR一致)
#define MOTOR_MIN_PWM_THRESHOLD 5000       // 最小PWM阈值

/* Exported macros -----------------------------------------------------------*/

/* Exported functions prototypes ---------------------------------------------*/

/**
 * @brief 创建电机实体
 * @param motor: 电机实体指针
 * @param htim: PWM定时器句柄
 * @param channel: PWM通道 (TIM_CHANNEL_1~4)
 * @param dir_port: 方向控制GPIO端口
 * @param dir_pin: 方向控制GPIO引脚
 * @param reverse: 电机安装方向 (0-正装, 1-反装)
 * @retval 0: 成功, -1: 参数错误
 */
int8_t Motor_Create(Motor_t* motor, 
                    TIM_HandleTypeDef* htim, 
                    uint32_t channel,
                    GPIO_TypeDef* dir_port, 
                    uint16_t dir_pin, 
                    uint8_t reverse);

/**
 * @brief 设置电机速度
 * @param motor: 电机实体指针
 * @param speed: 速度值 (-100 到 +100)
 *               正数为正转，负数为反转，0为停止
 * @retval 0: 成功, -1: 参数错误
 */
int8_t Motor_SetSpeed(Motor_t* motor, int8_t speed);

/**
 * @brief 停止电机
 * @param motor: 电机实体指针
 * @retval 0: 成功, -1: 参数错误
 */
int8_t Motor_Stop(Motor_t* motor);

/**
 * @brief 获取电机状态
 * @param motor: 电机实体指针
 * @retval 电机状态
 */
MotorState_t Motor_GetState(Motor_t* motor);

/**
 * @brief 使能/失能电机
 * @param motor: 电机实体指针
 * @param enable: 1-使能, 0-失能
 * @retval 0: 成功, -1: 参数错误
 */
int8_t Motor_Enable(Motor_t* motor, uint8_t enable);

/**
 * @brief 电机正反转测试函数
 * @param motor: 电机实体指针
 */
void Motor_DirectionTest(Motor_t* motor);

/**
 * @brief 设置电机速度（带调试信息）
 * @param motor: 电机实体指针
 * @param speed: 速度值 (-100 到 +100)
 * @retval 0: 成功, -1: 参数错误
 */
int8_t Motor_SetSpeed_Debug(Motor_t* motor, int8_t speed);

/**
 * @brief 双轮PID定速控制函数
 * @param left_target_speed: 左轮目标速度 (cm/s)
 * @param right_target_speed: 右轮目标速度 (cm/s)
 */
void Motor_set_speed(float left_target_speed, float right_target_speed);

/**
 * @brief 更高级的双轮PID定速控制函数（带参数调节）
 * @param left_target: 左轮目标速度 (cm/s)
 * @param right_target: 右轮目标速度 (cm/s)
 * @param kp, ki, kd: PID参数
 */
void Motor_set_speed_advanced(float left_target, float right_target, float kp, float ki, float kd);

#ifdef __cplusplus
}
#endif

#endif /* __bsp_motor_H__ */