/**
 * @file    loops.c
 * @brief   三环计算。建议按速度环 → 直立环 → 转向环 → 电机分配的顺序阅读。
 *
 * 约定：向前运动、车身前倾均为正。左轮快于右轮时差速为正。
 */
#include "loops.h"
#include "car_config.h"
#include "pid.h"
#include <math.h>

/* 01 · 速度外环 PI，每 50 ms 更新 --------------------------------------- */
float speed_loop(float target_rps, WheelSpeed wheels, float *integral)
{
    /* 两轮的平均速度代表前进速度。原地转向时，两轮反向且等速，平均值为 0。 */
    const float average = (wheels.left_rps + wheels.right_rps) * 0.5f;
    const float error = target_rps - average;

    /* 车速偏慢时给一个小的前倾目标，由直立环去跟踪这个角度。 */
    return pi_step(error, SPEED_KP, SPEED_KI, SPEED_DT, MAX_LEAN_DEG, integral);
}

/* 02 · 直立内环 PD，每 10 ms 更新 --------------------------------------- */
float angle_loop(float target_deg, const Attitude *pose)
{
    /* 车身比目标更向前倾，轮子要向前追赶重心，所以这里用实际角减目标角。 */
    const float error = pose->angle_deg - target_deg;
    const float mag = fabsf(error);

    /* 小角度降增益：平衡点附近（|误差| ≤ ANGLE_SOFT_DEG）用较低增益压抖动，
     * 超过后平滑过渡回 ANGLE_KP，保留大角度的强抗倒能力。这样既稳又抗倒。 */
    float kp = ANGLE_KP;
    if (mag < ANGLE_SOFT_DEG)
    {
        kp = ANGLE_SOFT_KP;
    }
    else if (mag < 2.0f * ANGLE_SOFT_DEG)
    {
        /* 中间段线性插值，避免增益突变引入新的抖动。 */
        const float t = (mag - ANGLE_SOFT_DEG) / ANGLE_SOFT_DEG;
        kp = ANGLE_SOFT_KP + (ANGLE_KP - ANGLE_SOFT_KP) * t;
    }

    const float proportional = kp * error;

    /* 阻尼项符号由实车验证：正号（+Kd*rate）在 Kp=45 时能稳定平衡，
     * 只表现为前后来回动；改成负号后出现左右大幅震荡。故保持正号。 */
    const float damping = ANGLE_KD * pose->rate_dps;
    return proportional + damping;
}

/* 03 · 转向环 PI，每 50 ms 更新，仅 C 模式启用 --------------------------- */
float turn_loop(float target_diff_rps, WheelSpeed wheels, float *integral)
{
    /* 反馈是左右轮速之差，无法从这个量直接得到车头的绝对朝向。 */
    const float difference = wheels.left_rps - wheels.right_rps;
    const float error = target_diff_rps - difference;
    return pi_step(error, TURN_KP, TURN_KI, SPEED_DT, MAX_DIFFERENCE, integral);
}

/* 04 · 分配左右轮输出，每 10 ms 执行 ------------------------------------ */
MotorOutput mix_wheels(float common_pwm, float diff_pwm)
{
    /* 差分只分一半给每侧。公共量 80、差分 20，得到左 90 和右 70。
     * 单轮触及上限后，实际指令平均值和差值可能都与期望不同。 */
    const float half = 0.5f * diff_pwm;
    return (MotorOutput){
        .left = (int16_t)limit_symmetric(common_pwm + half, PWM_LIMIT),
        .right = (int16_t)limit_symmetric(common_pwm - half, PWM_LIMIT)
    };
}
