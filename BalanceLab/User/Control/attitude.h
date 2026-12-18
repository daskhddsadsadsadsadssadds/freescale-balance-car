/**
 * @file    attitude.h
 * @brief   原始测量与角度估计的数据结构。
 *
 * 原始值保持芯片的计数单位，在 attitude.c 中统一换算成度和度每秒。
 */
#ifndef BALANCE_ATTITUDE_H
#define BALANCE_ATTITUDE_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    int16_t ax;       /* X 轴加速度原始值，竖直静置约为 +16384 */
    int16_t ay;       /* Y 轴加速度原始值，与 ax 一起确定倾角 */
    int16_t gz;       /* Z 轴角速度原始值，尚未扣除零偏（俯仰） */
    int16_t gy;       /* Y 轴角速度原始值，尚未扣除零偏（横滚，左右晃） */
} ImuSample;

typedef struct
{
    float angle_deg;  /* 融合角，直立环的角度反馈 */
    float rate_dps;   /* 去零偏后的俯仰角速度，供 D 项使用 */
    float accel_deg;  /* 本次重力角，受车身加减速影响 */
    float bias_raw;   /* 静止时 gz 的均值，仍为原始计数 */
    float roll_bias;  /* 静止时 gy 的均值，横滚零偏，仍为原始计数 */
    float roll_rate;  /* 去零偏后的横滚角速度，°/s，供横滚阻尼使用 */
} Attitude;

/** 竖直静止时调用。采样不合格返回 false，不更新原有状态。 */
bool attitude_calibrate(Attitude *state, const ImuSample *samples, unsigned count);

/** 每个直立周期调用一次。返回 false 时调用方应停止输出。 */
bool attitude_update(Attitude *state, ImuSample sample);

#endif /* BALANCE_ATTITUDE_H */
