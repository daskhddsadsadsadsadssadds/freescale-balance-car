/** @file deadzone.h  空载实验用的低速指令补偿，输入输出均为有符号千分比。 */
#ifndef BALANCE_DEADZONE_H
#define BALANCE_DEADZONE_H

#include "control.h"

/** 正反向对称、零点无偏移，不保存上一次的输出。 */
int16_t deadzone_apply(int16_t pwm);

/** 实车及架空实验共用。根据轮子位置和原指令正负，分别选择四个增量。 */
MotorOutput deadzone_wheels(MotorOutput raw);

/** 正转斜坡实验专用。elapsed_ms 从本次斜坡开始计时。 */
int16_t kick_trial_pwm(int16_t pwm, WheelSpeed speed, uint32_t elapsed_ms);

/** 仅供架空实验，输入为带方向的斜坡指令。 */
MotorOutput kick_independent(int16_t command, WheelSpeed speed, uint32_t elapsed_ms);

#endif
