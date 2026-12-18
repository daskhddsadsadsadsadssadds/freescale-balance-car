/**
 * @file    wheel_speed.h
 * @brief   轮速换算接口，独立于 HAL。
 *
 * 输入为定时器读数，返回轮端转速。左右顺序始终一致。
 */
#ifndef BALANCE_WHEEL_SPEED_H
#define BALANCE_WHEEL_SPEED_H

#include <stdint.h>

typedef struct
{
    float left_rps;   /* 左轮转/秒，向前为正 */
    float right_rps;  /* 右轮转/秒，向前为正 */
} WheelSpeed;

/** 两次采样间的有符号增量。有效条件为增量绝对值小于 32768。 */
int32_t encoder_delta(uint16_t now, uint16_t previous);

/** 原始增量包含安装方向，函数内部统一正负号。 */
WheelSpeed wheel_speed_from_counts(int32_t left_delta, int32_t right_delta);

#endif /* BALANCE_WHEEL_SPEED_H */
