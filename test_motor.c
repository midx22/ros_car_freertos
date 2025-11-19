/**
 * 电机测试文件 - 用于验证电机控制功能
 */
#include "MDK-ARM/application/bsp_motor.h"
#include "tim.h"
#include "gpio.h"

// 全局电机实例
Motor_t test_left_motor;
Motor_t test_right_motor;

/**
 * @brief 初始化测试电机
 */
void Test_Motor_Init(void)
{
    // 创建左电机：速度控制=CH2，方向控制=PE9
    Motor_Create(&test_left_motor, &htim1, TIM_CHANNEL_2, GPIOE, GPIO_PIN_9, 1);
    
    // 创建右电机：速度控制=CH4，方向控制=PE13  
    Motor_Create(&test_right_motor, &htim1, TIM_CHANNEL_4, GPIOE, GPIO_PIN_13, 0);
}

/**
 * @brief 电机正反转测试
 */
void Test_Motor_Direction_Simple(void)
{
    // 测试左电机正反转
    printf("\n=== 左电机测试 ===\r\n");
    Motor_DirectionTest(&test_left_motor);
    
    HAL_Delay(2000);
    
    // 测试右电机正反转  
    printf("\n=== 右电机测试 ===\r\n");
    Motor_DirectionTest(&test_right_motor);
}

/**
 * @brief 双电机同步测试
 */
void Test_Motor_Sync(void)
{
    printf("\n=== 双电机同步测试 ===\r\n");
    
    // 同时前进
    printf("双电机前进...\r\n");
    Motor_SetSpeed_Debug(&test_left_motor, 50);
    Motor_SetSpeed_Debug(&test_right_motor, 50);
    HAL_Delay(3000);
    
    // 停止
    printf("双电机停止...\r\n");
    Motor_SetSpeed_Debug(&test_left_motor, 0);
    Motor_SetSpeed_Debug(&test_right_motor, 0);
    HAL_Delay(1000);
    
    // 同时后退
    printf("双电机后退...\r\n");
    Motor_SetSpeed_Debug(&test_left_motor, -50);
    Motor_SetSpeed_Debug(&test_right_motor, -50);
    HAL_Delay(3000);
    
    // 停止
    Motor_SetSpeed_Debug(&test_left_motor, 0);
    Motor_SetSpeed_Debug(&test_right_motor, 0);
    
    printf("=== 双电机同步测试完成 ===\r\n");
}