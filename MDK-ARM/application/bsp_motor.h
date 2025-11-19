/*
 * motor_driver.h
 *
 * Created on: 2025年11月19日
 * Author: User
 */

#ifndef __bsp_motor_H_
#define __bsp_motor_H_

#include "main.h" // 引入HAL库定义

// ================= 配置区域 =================
// 对应 CubeMX 中设置的 Counter Period (ARR)
// 如果您的 ARR 设置的是 999，这里就写 1000 (0~1000)
#define MOTOR_PWM_MAX  8399

// 限制幅值，防止输入的数值超过 PWM 最大量程
#define CLAMP(x, min, max) ((x) < (min) ? (min) : ((x) > (max) ? (max) : (x)))

// ================= 函数声明 =================

/**
 * @brief 初始化电机 PWM 通道
 */
void Motor_Init(void);

/**
 * @brief 设置电机速度和方向
 * @param motor_id 1 或 2 (代表两个电机)
 * @param speed 速度值，范围 -MOTOR_PWM_MAX 到 +MOTOR_PWM_MAX
 * 正数代表正转，负数代表反转，0 代表停止
 */
void Motor_SetSpeed(uint8_t motor_id, int16_t speed);

#endif /* INC_MOTOR_DRIVER_H_ */