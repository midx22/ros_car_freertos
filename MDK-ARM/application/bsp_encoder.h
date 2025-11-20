#ifndef __BSP_ENCODER_H__
#define __BSP_ENCODER_H__

#include "main.h"
#include "tim.h"

#ifdef __cplusplus
extern "C" {
#endif

// 编码器每转一圈的脉冲数 (PPR)
#define ENCODER_PPR (13 * 30 * 4) // 13线/相, 20倍减速比, 4倍频
// 车轮直径 (单位: 厘米)
#define WHEEL_DIAMETER_CM 6.5f

// 自动计算周长和采样时间
#define PI 3.14159265f
#define WHEEL_CIRCUMFERENCE_CM (WHEEL_DIAMETER_CM * PI)
#define SAMPLING_TIME_S 0.01f // 采样时间, 与 Scheduler 中的任务周期一致 (10ms)

// 机器人物理参数
#define WHEEL_BASE_CM 12.0f  // 轮距12cm
#define WHEEL_BASE_M 0.12f   // 轮距0.12m

/* 编码器硬件配置 */
#define ENCODER_LEFT_TIM            (&htim3)    // 左轮编码器 TIM3
#define ENCODER_RIGHT_TIM           (&htim4)    // 右轮编码器 TIM4

/* 编码器数据 */
typedef struct {
    int32_t left_count;         // 左轮累计脉冲数
    int32_t right_count;        // 右轮累计脉冲数
    int16_t left_speed;         // 左轮速度 (脉冲/10ms)
    int16_t right_speed;        // 右轮速度 (脉冲/10ms)
} Encoder_Data_t;

/* 机器人位姿数据 */
typedef struct {
    float x;            // X坐标 (m)
    float y;            // Y坐标 (m) 
    float theta;        // 航向角 (弧度)
    float vx;           // 线速度 (m/s)
    float vy;           // 侧向速度 (m/s, 差速轮为0)
    float omega;        // 角速度 (rad/s)
} RobotPose_t;

/* 全局编码器数据 */
extern Encoder_Data_t encoder_data;

/* 全局机器人位姿数据 */
extern RobotPose_t robot_pose;

/* 函数声明 */
void Encoder_Init(void);
void Encoder_Update(void);      // 在定时器中断中调用
void Encoder_Reset(void);

/* 速度计算函数 */
float Encoder_GetLeftSpeed_CmPerSec(void);     // 获取左轮速度 (cm/s)
float Encoder_GetRightSpeed_CmPerSec(void);    // 获取右轮速度 (cm/s)
float Encoder_GetLeftSpeed_MPerSec(void);      // 获取左轮速度 (m/s)
float Encoder_GetRightSpeed_MPerSec(void);     // 获取右轮速度 (m/s)
float Encoder_GetLeftRPM(void);                // 获取左轮转速 (RPM)
float Encoder_GetRightRPM(void);               // 获取右轮转速 (RPM)
float Encoder_GetAverageSpeed_CmPerSec(void);  // 获取平均速度 (cm/s)
float Encoder_GetSpeedDifference_CmPerSec(void); // 获取速度差 (cm/s)

/* 里程计算函数 */
float Encoder_GetLeftDistance_Cm(void);        // 获取左轮累计距离 (cm)
float Encoder_GetRightDistance_Cm(void);       // 获取右轮累计距离 (cm)
float Encoder_GetLeftDistance_M(void);         // 获取左轮累计距离 (m)
float Encoder_GetRightDistance_M(void);        // 获取右轮累计距离 (m)
float Encoder_GetAverageDistance_Cm(void);     // 获取平均距离 (cm)
float Encoder_GetAverageDistance_M(void);      // 获取平均距离 (m)

/* 机器人位姿解算函数 */
void Robot_UpdatePose(float mpu_yaw_rad);       // 更新机器人位姿
RobotPose_t* Robot_GetPose(void);              // 获取机器人当前位姿
void Robot_ResetPose(void);                    // 重置机器人位姿
float Robot_GetLinearVelocity(void);           // 获取线速度 (m/s)
float Robot_GetAngularVelocity(void);          // 获取角速度 (rad/s)

/* 数据读取宏定义 - 直接访问更高效 */
#define GET_LEFT_COUNT()        (encoder_data.left_count)
#define GET_RIGHT_COUNT()       (encoder_data.right_count)
#define GET_LEFT_SPEED()        (encoder_data.left_speed)
#define GET_RIGHT_SPEED()       (encoder_data.right_speed)

#ifdef __cplusplus
}
#endif

#endif /* __ENCODER_BSP_H__ */