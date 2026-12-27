/**
 * @file    loops.h
 * @brief   三条控制环及左右轮指令分配。
 *
 * 外环各更新自己的积分；内环和混合函数只计算本次输出。
 */
#ifndef BALANCE_LOOPS_H
#define BALANCE_LOOPS_H

#include "control.h"

/** 平均轮速误差（转/秒）→ 目标倾角（°）。 */
float speed_loop(float target_rps, WheelSpeed wheels, float *integral);

/** 左右差速误差（转/秒）→ 两轮指令差（‰）。 */
float turn_loop(float target_diff_rps, WheelSpeed wheels, float *integral);

/** 实际角、目标角和角速度 → 两轮公共指令（‰）。 */
float angle_loop(float target_deg, const Attitude *pose);

/** 公共量与差分量合成两轮指令，并对各轮独立限幅。 */
MotorOutput mix_wheels(float common_pwm, float diff_pwm);

#endif /* BALANCE_LOOPS_H */
