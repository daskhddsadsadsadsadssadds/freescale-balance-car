/**
 * @file    pid.c
 * @brief   对称限幅与带抗饱和处理的 PI 控制。
 *
 * 速度和转向都需要消除持续偏差，因此共用 PI。直立环的 D 项直接使用陀螺仪。
 */
#include "pid.h"
#include <math.h>

/* 01 · 正反方向采用相同上限 ---------------------------------------------- */
float limit_symmetric(float value, float maximum)
{
    return fminf(maximum, fmaxf(-maximum, value));
}

/* 02 · 比例响应当前误差，积分补偿长期偏差 -------------------------------- */
float pi_step(float error, float kp, float ki, float dt_s, float maximum, float *integral)
{
    /* 先试算。误差持续时间越长，积分修正越多，但不超过允许范围。 */
    const float next = limit_symmetric(*integral + ki * error * dt_s, maximum);
    const float candidate = kp * error + next;

    /* 已到上限还想继续增大时冻结积分。误差反向时允许积分退回来。 */
    if (fabsf(candidate) <= maximum || candidate * error < 0.0f)
    {
        *integral = next;
    }

    /* 积分限幅和总输出限幅用途不同，比例项也可能单独越界。 */
    return limit_symmetric(kp * error + *integral, maximum);
}
