#include "bsp_encoder.h"
#include <math.h>  // 添加数学库支持

/* 全局编码器数据 */
Encoder_Data_t encoder_data = {0};

/* 全局机器人位姿数据 */
RobotPose_t robot_pose = {0};

/* 私有变量 */
static uint16_t last_left_count = 0;
static uint16_t last_right_count = 0;
static uint8_t encoder_initialized = 0;

/* 位姿解算私有变量 */
static uint32_t last_pose_time = 0;
static int32_t last_pose_left_count = 0;
static int32_t last_pose_right_count = 0;
static uint8_t pose_initialized = 0;

/**
 * @brief 编码器初始化
 */
void Encoder_Init(void)
{
    if (encoder_initialized) {
        return;
    }

    /* 启动编码器 */
    HAL_TIM_Encoder_Start(ENCODER_LEFT_TIM, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(ENCODER_RIGHT_TIM, TIM_CHANNEL_ALL);

    /* 重置计数器 */
    __HAL_TIM_SET_COUNTER(ENCODER_LEFT_TIM, 0);
    __HAL_TIM_SET_COUNTER(ENCODER_RIGHT_TIM, 0);

    /* 初始化数据 */
    encoder_data.left_count = 0;
    encoder_data.right_count = 0;
    encoder_data.left_speed = 0;
    encoder_data.right_speed = 0;
    
    last_left_count = 0;
    last_right_count = 0;
    
    encoder_initialized = 1;
}

/**
 * @brief 编码器数据更新 (在TIM2中断中调用)
 */
void Encoder_Update(void)
{
    if (!encoder_initialized) {
        return;
    }

    /* 读取当前计数 */
    uint16_t left_now = __HAL_TIM_GET_COUNTER(ENCODER_LEFT_TIM);
    uint16_t right_now = __HAL_TIM_GET_COUNTER(ENCODER_RIGHT_TIM);

    /* 计算增量 */
    int16_t left_delta = (int16_t)(left_now - last_left_count);
    int16_t right_delta = (int16_t)(right_now - last_right_count);

    /* 更新累计计数 */
    encoder_data.left_count += left_delta;
    encoder_data.right_count += right_delta;

    /* 更新速度 */
    encoder_data.left_speed = left_delta;
    encoder_data.right_speed = right_delta;

    /* 保存当前值 */
    last_left_count = left_now;
    last_right_count = right_now;
}

/**
 * @brief 重置编码器数据
 */
void Encoder_Reset(void)
{
    if (!encoder_initialized) {
        return;
    }

    /* 重置硬件计数器 */
    __HAL_TIM_SET_COUNTER(ENCODER_LEFT_TIM, 0);
    __HAL_TIM_SET_COUNTER(ENCODER_RIGHT_TIM, 0);

    /* 清零数据 */
    encoder_data.left_count = 0;
    encoder_data.right_count = 0;
    encoder_data.left_speed = 0;
    encoder_data.right_speed = 0;
    
    last_left_count = 0;
    last_right_count = 0;
}

/**
 * @brief 获取左轮速度 (cm/s)
 * @retval 左轮线速度 (厘米/秒)
 */
float Encoder_GetLeftSpeed_CmPerSec(void)
{
    return (float)encoder_data.left_speed * WHEEL_CIRCUMFERENCE_CM / (ENCODER_PPR * SAMPLING_TIME_S);
}

/**
 * @brief 获取右轮速度 (cm/s)
 * @retval 右轮线速度 (厘米/秒)
 */
float Encoder_GetRightSpeed_CmPerSec(void)
{
    return (float)encoder_data.right_speed * WHEEL_CIRCUMFERENCE_CM / (ENCODER_PPR * SAMPLING_TIME_S);
}

/**
 * @brief 获取左轮速度 (m/s)
 * @retval 左轮线速度 (米/秒)
 */
float Encoder_GetLeftSpeed_MPerSec(void)
{
    return Encoder_GetLeftSpeed_CmPerSec() / 100.0f;
}

/**
 * @brief 获取右轮速度 (m/s)
 * @retval 右轮线速度 (米/秒)
 */
float Encoder_GetRightSpeed_MPerSec(void)
{
    return Encoder_GetRightSpeed_CmPerSec() / 100.0f;
}

/**
 * @brief 获取左轮转速 (RPM)
 * @retval 左轮转速 (转/分)
 */
float Encoder_GetLeftRPM(void)
{
    return (float)encoder_data.left_speed * 60.0f / (ENCODER_PPR * SAMPLING_TIME_S);
}

/**
 * @brief 获取右轮转速 (RPM)
 * @retval 右轮转速 (转/分)
 */
float Encoder_GetRightRPM(void)
{
    return (float)encoder_data.right_speed * 60.0f / (ENCODER_PPR * SAMPLING_TIME_S);
}

/**
 * @brief 获取平均速度 (cm/s)
 * @retval 平均线速度 (厘米/秒)
 */
float Encoder_GetAverageSpeed_CmPerSec(void)
{
    return (Encoder_GetLeftSpeed_CmPerSec() + Encoder_GetRightSpeed_CmPerSec()) / 2.0f;
}

/**
 * @brief 获取速度差 (cm/s)
 * @retval 速度差 右轮-左轮 (厘米/秒)
 */
float Encoder_GetSpeedDifference_CmPerSec(void)
{
    return Encoder_GetRightSpeed_CmPerSec() - Encoder_GetLeftSpeed_CmPerSec();
}

/**
 * @brief 获取左轮累计距离 (cm)
 * @retval 左轮累计距离 (厘米)
 */
float Encoder_GetLeftDistance_Cm(void)
{
    return (float)encoder_data.left_count * WHEEL_CIRCUMFERENCE_CM / ENCODER_PPR;
}

/**
 * @brief 获取右轮累计距离 (cm)
 * @retval 右轮累计距离 (厘米)
 */
float Encoder_GetRightDistance_Cm(void)
{
    return (float)encoder_data.right_count * WHEEL_CIRCUMFERENCE_CM / ENCODER_PPR;
}

/**
 * @brief 获取左轮累计距离 (m)
 * @retval 左轮累计距离 (米)
 */
float Encoder_GetLeftDistance_M(void)
{
    return Encoder_GetLeftDistance_Cm() / 100.0f;
}

/**
 * @brief 获取右轮累计距离 (m)
 * @retval 右轮累计距离 (米)
 */
float Encoder_GetRightDistance_M(void)
{
    return Encoder_GetRightDistance_Cm() / 100.0f;
}

/**
 * @brief 获取平均累计距离 (cm)
 * @retval 平均累计距离 (厘米)
 */
float Encoder_GetAverageDistance_Cm(void)
{
    return (Encoder_GetLeftDistance_Cm() + Encoder_GetRightDistance_Cm()) / 2.0f;
}

/**
 * @brief 获取平均累计距离 (m)
 * @retval 平均累计距离 (米)
 */
float Encoder_GetAverageDistance_M(void)
{
    return Encoder_GetAverageDistance_Cm() / 100.0f;
}

/*
 * ========== 机器人位姿解算函数 ==========
 */

/**
 * @brief 更新机器人位姿 (微分驱动模型)
 * @param mpu_yaw_rad MPU6050提供的航向角 (弧度)
 */
void Robot_UpdatePose(float mpu_yaw_rad)
{
    uint32_t current_time = HAL_GetTick();
    
    // 获取当前编码器数据
    int32_t current_left = encoder_data.left_count;
    int32_t current_right = encoder_data.right_count;
    
    // 首次运行初始化
    if (!pose_initialized) {
        last_pose_time = current_time;
        last_pose_left_count = current_left;
        last_pose_right_count = current_right;
        robot_pose.theta = mpu_yaw_rad;  // 初始航向角
        pose_initialized = 1;
        return;
    }
    
    // 计算时间差 (秒)
    float dt = (current_time - last_pose_time) / 1000.0f;
    if (dt <= 0) return; // 防止遤0
    
    // 计算编码器增量
    int32_t delta_left = current_left - last_pose_left_count;
    int32_t delta_right = current_right - last_pose_right_count;
    
    // 转换为轮子移动距离 (米)
    float left_distance = (float)delta_left * WHEEL_CIRCUMFERENCE_CM / (ENCODER_PPR * 100.0f);
    float right_distance = (float)delta_right * WHEEL_CIRCUMFERENCE_CM / (ENCODER_PPR * 100.0f);
    
    // 微分驱动运动学计算
    float center_distance = (left_distance + right_distance) / 2.0f;  // 中心移动距离
    float encoder_delta_theta = (right_distance - left_distance) / WHEEL_BASE_M;  // 编码器角度变化
    
    // 使用MPU6050的航向角作为主要角度源
    robot_pose.theta = mpu_yaw_rad;
    
    // 更新机器人位置
    robot_pose.x += center_distance * cosf(robot_pose.theta);
    robot_pose.y += center_distance * sinf(robot_pose.theta);
    
    // 计算速度
    robot_pose.vx = center_distance / dt;  // 线速度 (m/s)
    robot_pose.vy = 0.0f;  // 微分驱动无侧向速度
    robot_pose.omega = encoder_delta_theta / dt;   // 角速度 (rad/s)
    
    // 更新历史数据
    last_pose_time = current_time;
    last_pose_left_count = current_left;
    last_pose_right_count = current_right;
}

/**
 * @brief 获取机器人当前位姿
 * @retval 机器人位姿结构体指针
 */
RobotPose_t* Robot_GetPose(void)
{
    return &robot_pose;
}

/**
 * @brief 重置机器人位姿
 */
void Robot_ResetPose(void)
{
    robot_pose.x = 0.0f;
    robot_pose.y = 0.0f;
    robot_pose.theta = 0.0f;
    robot_pose.vx = 0.0f;
    robot_pose.vy = 0.0f;
    robot_pose.omega = 0.0f;
    
    pose_initialized = 0;
}

/**
 * @brief 获取线速度 (m/s)
 * @retval 线速度
 */
float Robot_GetLinearVelocity(void)
{
    return robot_pose.vx;
}

/**
 * @brief 获取角速度 (rad/s)
 * @retval 角速度
 */
float Robot_GetAngularVelocity(void)
{
    return robot_pose.omega;
}