/**
 * @file    wheel_speed.c
 * @brief   把左右编码器的计数差换算成轮端转速。
 *
 * 例：左轮 −78、右轮 +78，50 ms 采样，1560 计数/圈，两轮均为 +1 转/秒。
 */
#include "wheel_speed.h"
#include "car_config.h"

/* 01 · 处理 16 位计数器回绕 --------------------------------------------- */
/* 例如从 65534 走到 1，实际只前进了 3 个计数。先保留低 16 位，再还原方向。 */
int32_t encoder_delta(uint16_t now, uint16_t previous)
{
    const uint16_t diff = (uint16_t)(now - previous);
    return diff < 32768U ? (int32_t)diff : (int32_t)diff - 65536;
}

/* 02 · 轮端速度 = 计数增量 ÷ 每圈计数 ÷ 采样秒数 -------------------------- */
WheelSpeed wheel_speed_from_counts(int32_t left_delta, int32_t right_delta)
{
    const float scale = 1.0f / (COUNTS_PER_REV * SPEED_DT);
    return (WheelSpeed){
        .left_rps = LEFT_ENCODER_SIGN * (float)left_delta * scale,
        .right_rps = RIGHT_ENCODER_SIGN * (float)right_delta * scale
    };
}
