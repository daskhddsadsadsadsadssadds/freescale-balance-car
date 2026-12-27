/**
 * @file    encoder.c
 * @brief   左轮 TIM2（PA0、PA1），右轮 TIM3（PA6、PA7）。
 *
 * 两个计数器均由 CubeMX 配成编码器 TI12 模式，ARR 为 65535。
 */
#include "encoder.h"
#include "tim.h"

/* 01 · 上次采样的计数器快照。两次读数之间不主动清零计数器。 */
static uint16_t previous_left;
static uint16_t previous_right;

void encoder_snapshot(volatile uint16_t *left, volatile uint16_t *right)
{
    *left = previous_left;
    *right = previous_right;
}

/* 02 · 启动编码器，两个通道共同判断转向 --------------------------------- */
bool encoder_start(void)
{
    if (HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL) != HAL_OK ||
        HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL) != HAL_OK)
    {
        return false;
    }
    previous_left = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
    previous_right = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
    return true;
}

/* 03 · 同一周期内读两轮，各自减去上次快照 -------------------------------- */
WheelSpeed encoder_measure(void)
{
    const uint16_t left = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
    const uint16_t right = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
    const int32_t left_delta = encoder_delta(left, previous_left);
    const int32_t right_delta = encoder_delta(right, previous_right);

    /* 先算完增量再更新起点。串口显示直接读缓存，不能再调用一次本函数。 */
    previous_left = left;
    previous_right = right;
    return wheel_speed_from_counts(left_delta, right_delta);
}
