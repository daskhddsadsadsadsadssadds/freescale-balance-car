/**
 * @file    wheel_sync.c
 * @brief   双轮转速同步，纠正左右轮因摩擦/装配差异产生的转速不一致。
 *
 * 平衡车直线行进时，理想情况左右轮转速完全相等。但两个电机、两套齿轮的
 * 摩擦和间隙不可能一模一样，会导致一侧快一侧慢，车走不直、甚至自转。
 *
 * 本模块在「原地/直线」状态下，比较左右轮实测转速，给快的一侧减一点 PWM、
 * 慢的一侧加一点 PWM（等量反向，不改变两轮平均输出），让两轮趋于同步。
 * 它只在两轮都在「朝同一方向转」时生效，刹车、换向、单轮停转时立即清空
 * 旧修正，避免在转向时错误地把轮差「纠正」掉。
 */
#include "wheel_sync.h"
#include "car_config.h"
#include <math.h>
#include <stdlib.h>

/* 仅两轮都在跟随当前方向时纠偏。刹车、换向、单轮停转时清空旧修正。 */
MotorOutput wheel_sync_step(WheelSync *state, const Controller *car,
                            const Attitude *pose, WheelSpeed wheels,
                            bool fresh, MotorOutput pwm)
{
    /* 只在原地静止平衡时同步：速度模式、无差速/前进目标、姿态平稳、
     * 轮速数据有效、两轮指令同向、且轮速与指令同向（确实在朝指令方向转）。 */
    if (car->mode != MODE_SPEED || car->target_diff_rps != 0.0f || car->target_rps != 0.0f ||
        !(fabsf(pose->angle_deg) < PUSH_MIN_DEG) ||
        !(fabsf(pose->rate_dps) < PUSH_MIN_DPS) ||
        !isfinite(wheels.left_rps) || !isfinite(wheels.right_rps) ||
        pwm.left * wheels.left_rps <= 0.0f || pwm.right * wheels.right_rps <= 0.0f ||
        (int32_t)pwm.left * pwm.right <= 0)
    {
        *state = (WheelSync){0};
        return pwm;
    }

    if (fresh)
    {
        /* 先扣除一个计数的噪声。倒车时差值自动变号，仍是快轮减力。
         * 修正量 = 限幅(SYNC_KP × 轮速差)，整个测速周期（50ms）内保持不变，
         * 用 remaining 倒计时，到点后下一轮重新采样。 */
        const float diff = wheels.left_rps - wheels.right_rps;
        const float gap = fmaxf(0.0f, fabsf(diff) - SYNC_NOISE_RPS);
        const int step = (int)(fminf(SYNC_KP * gap, SYNC_LIMIT) + 0.5f);
        state->correction = diff > 0.0f ? step : -step;
        state->remaining = SPEED_DIVIDER;
    }
    if (!state->remaining) { return pwm; }
    --state->remaining;

    /* 两侧使用相同修正量，遇到限幅或可能改变方向时保留原输出。 */
    const int left = pwm.left - state->correction;
    const int right = pwm.right + state->correction;
    if (abs(left) > PWM_LIMIT || abs(right) > PWM_LIMIT ||
        left * pwm.left <= 0 || right * pwm.right <= 0)
    {
        *state = (WheelSync){0};
        return pwm;
    }
    return (MotorOutput){(int16_t)left, (int16_t)right};
}
