/**
 * @file    encoder.h
 * @brief   双轮编码器采样接口。
 *
 * 方向校正和轮速换算放在 Control/wheel_speed.c，便于在电脑上验证。
 */
#ifndef BALANCE_ENCODER_H
#define BALANCE_ENCODER_H

#include "wheel_speed.h"
#include <stdbool.h>

/** 启动两个计数器并记录起点，避免把初始读数算进第一帧。 */
bool encoder_start(void);

/** 每 SPEED_DT 秒调用一次。每次读取后都会移动采样起点。 */
WheelSpeed encoder_measure(void);

/** 复用最近一次测速的原始计数，不重复读表或移动计数起点。 */
void encoder_snapshot(volatile uint16_t *left, volatile uint16_t *right);

#endif /* BALANCE_ENCODER_H */
