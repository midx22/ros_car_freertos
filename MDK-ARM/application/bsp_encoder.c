#include "bsp_encoder.h"

/* 全局编码器数据 */
Encoder_Data_t encoder_data = {0};

/* 私有变量 */
static uint16_t last_left_count = 0;
static uint16_t last_right_count = 0;
static uint8_t encoder_initialized = 0;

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