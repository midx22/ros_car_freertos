#ifndef __BSP_ENCODER_H__
#define __BSP_ENCODER_H__

#include "main.h"
#include "tim.h"

#ifdef __cplusplus
extern "C" {
#endif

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

/* 全局编码器数据 */
extern Encoder_Data_t encoder_data;

/* 函数声明 */
void Encoder_Init(void);
void Encoder_Update(void);      // 在定时器中断中调用
void Encoder_Reset(void);

/* 数据读取宏定义 - 直接访问更高效 */
#define GET_LEFT_COUNT()        (encoder_data.left_count)
#define GET_RIGHT_COUNT()       (encoder_data.right_count)
#define GET_LEFT_SPEED()        (encoder_data.left_speed)
#define GET_RIGHT_SPEED()       (encoder_data.right_speed)

#ifdef __cplusplus
}
#endif

#endif /* __ENCODER_BSP_H__ */