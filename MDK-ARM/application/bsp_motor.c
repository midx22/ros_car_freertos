/*
 * motor_driver.c
 *
 * Created on: 2025年11月19日
 * Author: User
 */

#include "bsp_motor.h"
#include "tim.h" // 必须包含 tim.h 以获取 htim1 变量
#include <math.h>
#include <stdlib.h> // 用于 abs()

// 如果 tim.h 中没有暴露 htim1，取消下面这行的注释：
extern TIM_HandleTypeDef htim1;

// ==========================================
// 硬件映射说明 (基于 STM32F4 等 TIM1 重映射到 PE 口)
// ==========================================
// Motor 1:
//   - IN1 -> PE9  (TIM1_CH1)
//   - IN2 -> PE11 (TIM1_CH2)
// Motor 2:
//   - IN1 -> PE13 (TIM1_CH3)
//   - IN2 -> PE14 (TIM1_CH4)
// ==========================================

void Motor_Init(void)
{
    // 启动 TIM1 的 4 个 PWM 通道
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
}

void Motor_SetSpeed(uint8_t motor_id, int16_t speed)
{
    // 1. 速度限幅
    speed = CLAMP(speed, -MOTOR_PWM_MAX, MOTOR_PWM_MAX);

    // 2. 计算 PWM 值
    // DRV8871 逻辑：正转(IN1 PWM, IN2 LOW), 反转(IN1 LOW, IN2 PWM)
    uint16_t pwm_val = (uint16_t)abs(speed);

    if (motor_id == 1)
    {
        if (speed > 0) // 正转
        {
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, pwm_val); // PE9
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);       // PE11
        }
        else if (speed < 0) // 反转
        {
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);       // PE9
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, pwm_val); // PE11
        }
        else // 停止
        {
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
        }
    }
    else if (motor_id == 2)
    {
        if (speed > 0) // 正转
        {
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, pwm_val); // PE13
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, 0);       // PE14
        }
        else if (speed < 0) // 反转
        {
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0);       // PE13
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, pwm_val); // PE14
        }
        else // 停止
        {
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0);
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, 0);
        }
    }
}