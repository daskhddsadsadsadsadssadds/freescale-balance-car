/**
 * @file    pid.h
 * @brief   控制器基础运算，供速度环、转向环和输出混合使用。
 *
 * 积分状态由调用者分别保存，两个 PI 环之间不会共用历史误差。
 */
#ifndef BALANCE_PID_H
#define BALANCE_PID_H

/** 将 value 限制在 [-maximum, +maximum]，maximum 应为正。 */
float limit_symmetric(float value, float maximum);

/** 位置式 PI。dt_s 为两次更新相隔的秒数，integral 指向已乘 Ki 的积分项。 */
float pi_step(float error, float kp, float ki, float dt_s, float maximum, float *integral);

#endif /* BALANCE_PID_H */
