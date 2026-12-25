/**
 * @file ground.c
 * @brief 防倒架内的直立 PD 短测。检查保护条件，处理落地专用的输出补偿。
 * 车身支撑、地面行程限位和人工断电能力必须在实车测试前单独确认。
 */
#include "ground.h"
#include "car_config.h"
#include <math.h>

_Static_assert(GROUND_PWM <= PWM_LIMIT, "Ground limit exceeds motor limit");
_Static_assert(GROUND_FIRST_MS >= CONTROL_MS * SPEED_DIVIDER, "Check encoder interval");

#ifdef GROUND_DZ
/* 输入、输出均为千分比。上次落地的 18～19‰ 没有起转，
 * 70‰ 是架空参考值。两轮共用曲线，避免主动引入转向。 */
int16_t ground_compensate(int16_t pwm)
{
    const int magnitude = pwm < 0 ? -(int)pwm : pwm;
    if (magnitude <= 6) { return pwm; } /* 零点附近不放大细小波动 */
    int out;
    if (magnitude < 18)
    {
        /* 在 (6,6) 与 (18,70) 之间线性过渡，除法前加半个分母做四舍五入。 */
        out = 6 + ((magnitude - 6) * 64 + 6) / 12;
    }
    else if (magnitude < GROUND_PWM)
    {
        /* 留出 70～80‰ 的调节余量，最终仍由原有的限幅逻辑把关。 */
        out = 70 + ((magnitude - 18) * 10 + 31) / 62;
    }
    else { out = GROUND_PWM; }
    return (int16_t)(pwm < 0 ? -out : out);
}
#endif

#ifdef GROUND_FEEDBACK
/* 只补偿尚未跟上的轮子。计数由原保护逻辑维护，这里只读，不能延后停机。 */
static int16_t assist_wheel(int16_t base, int16_t previous, float speed,
                            unsigned lag, int direction)
{
    const int demand = base * direction;
    const int last = previous * direction;
    /* 降幅、换向或车轮已经转动时，立即交还给直立环。 */
    if (lag < 2U || demand < 70 || last < 70 || !isfinite(speed) || fabsf(speed) >= 0.03f)
    {
        return base;
    }
    /* 每 10 ms 最多比上帧增加 1‰，附加量最多 5‰。不拖延原始指令上升。 */
    int target = demand + 5;
    if (target > last + 1) { target = last + 1; }
    if (target < demand) { target = demand; }
    if (target > GROUND_PWM) { target = GROUND_PWM; }
    return (int16_t)(direction * target);
}

MotorOutput ground_feedback(const Sweep *s, MotorOutput base, WheelSpeed speed)
{
    const int dir = s->tracking.direction;
    if (dir != 1 && dir != -1) { return base; }
    const MotorOutput prev = s->tracking.previous;
    return (MotorOutput){
        assist_wheel(base.left, prev.left, speed.left_rps, s->tracking.left, dir),
        assist_wheel(base.right, prev.right, speed.right_rps, s->tracking.right, dir)
    };
}
#endif

/* 冲击识别：区分「碰撞产生的瞬时加速度」与「真实倒伏」。
 * 关键判据是角速度：真实倒伏时车身角速度会持续爬升（触发时通常 >30°/s），
 * 而碰撞冲击只产生瞬时加速度，角速度几乎不变。因此当重力角越界、但融合角
 * 与角速度都还很小时，判定为冲击，暂缓停机，交给后续帧复核。
 * 注意：不用加速度模长判据——真实倒伏时轮子加速同样会叠加水平加速度，
 * 使模长偏离 1g，模长门控会同时误拦真实倒伏。 */
bool ground_is_shock(const Attitude *pose)
{
    /* 融合角与角速度都还很小，说明车身没来得及真正倾斜，是冲击而非倒伏。 */
    return fabsf(pose->angle_deg) < 4.0f && fabsf(pose->rate_dps) < 10.0f;
}

SweepResult ground_check(Sweep *s, const Attitude *pose, WheelSpeed v,
                         bool fresh, uint32_t now)
{
    /* 01 · 等待与动力分别计时，动力最多 1 秒。 */
    const uint32_t elapsed = now - s->started;
    if (elapsed >= GROUND_WAIT_MS + GROUND_RUN_MS)
    {
        return s->driving ? SWEEP_DONE : SWEEP_TIMEOUT;
    }
    /* 测速正常间隔为 50 ms。连续缺失时不能靠旧轮速继续驱动。 */
    if (now - s->changed >= 100U) { return SWEEP_NO_SPEED; }
    if (fresh) { s->changed = now; }

    /* 02 · 校准已在上电时完成。等待期间持续检查姿态和轮速。
     * 启动门槛放宽：不要求精确竖直，只排除「快倒/明显在晃」的危险姿态，
     * 让车在接近平衡点（无需精确 0°）时即可进入驱动。 */
    if (!s->driving)
    {
        if (fabsf(pose->angle_deg) > 8.0f || fabsf(pose->rate_dps) >= 20.0f) { return SWEEP_LIMIT; }
        if (fabsf(v.left_rps) >= 0.05f || fabsf(v.right_rps) >= 0.05f)
        {
            return SWEEP_MOVING;
        }
#ifndef GROUND_FAST_ENTRY
        if (fresh) { ++s->rest_samples; }
        if (elapsed < GROUND_WAIT_MS) { return SWEEP_ACTIVE; }
        if (s->rest_samples < 18U) { return SWEEP_NO_SPEED; }
#else
        if (elapsed > GROUND_FIRST_MS || (!fresh && elapsed == GROUND_FIRST_MS))
        {
            return SWEEP_NO_SPEED;
        }
        if (!fresh) { return SWEEP_ACTIVE; }
#endif
        s->driving = true;
        return SWEEP_ACTIVE;
    }

    /* 03 · 越界直接结束。只监视轮速，不用它调节目标角。 */
    if (fabsf(pose->angle_deg) >= 5.0f) { return SWEEP_PITCH; }
    /* 重力角越界需先排除平移冲击：碰撞只产生瞬时加速度，车身融合角、
     * 角速度尚未跟上（ground_is_shock 判定），此时暂缓停机，交给后续帧复核。 */
    if (fabsf(pose->accel_deg) >= 9.0f && !ground_is_shock(pose))
    {
        return SWEEP_ACCEL;
    }
    if (fabsf(pose->rate_dps) >= 30.0f) { return SWEEP_RATE; }
    if (fabsf(v.left_rps) >= 0.6f) { return SWEEP_LEFT; }
    if (fabsf(v.right_rps) >= 0.6f) { return SWEEP_RIGHT; }
    if (fabsf(v.left_rps - v.right_rps) >= 0.25f) { return SWEEP_SKEW; }
    if (fresh)
    {
        /* 每帧取较快轮的绝对值，正反向不能互相抵消。该估计不含停机滑行。 */
        s->tracking.travel += fmaxf(fabsf(v.left_rps), fabsf(v.right_rps)) * SPEED_DT;
        if (s->tracking.travel >= 0.15f) { return SWEEP_TRAVEL; }
    }
    return SWEEP_ACTIVE;
}
