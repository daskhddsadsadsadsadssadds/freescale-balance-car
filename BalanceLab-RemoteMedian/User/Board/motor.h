/**
 * @file    motor.h
 * @brief   TB6612 双路电机输出接口。
 *
 * 左轮 PA8 / PB0 / PB1，右轮 PA11 / PA9 / PA10。STBY 由硬件上拉。
 */
#ifndef BALANCE_MOTOR_H
#define BALANCE_MOTOR_H

#include "control.h"

/** 在 MX_TIM1_Init 之后调用，两个 PWM 通道从零占空比启动。 */
bool motor_start(void);

/** 输入为左右带符号指令，单位为千分比。 */
void motor_apply(MotorOutput output);

/** 硬件故障或任务超时使用，关闭 TIM1 主输出，复位前不恢复。 */
void motor_disable_pwm(void);

#endif /* BALANCE_MOTOR_H */
