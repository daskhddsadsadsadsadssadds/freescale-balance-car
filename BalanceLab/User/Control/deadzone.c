/**
 * @file    deadzone.c
 * @brief   低速区的平滑补偿。
 *
 * 【为什么需要死区补偿】
 * 电机存在「起转死区」：占空比太低时（约 <70‰），电机克服不了静摩擦力，
 * 根本转不动。而两轮平衡车在接近平衡点时，直立环输出的修正量往往只有
 * 几十‰，直接输出会导致电机「对小角度微调完全无响应」，表现为：
 *   → 反应慢、站不住、朝一边倒（因为小的纠偏指令发不出力）。
 *
 * 解决办法：在小指令区间（DZ_START ~ DZ_END 之间）把指令「抬高」到能起转
 * 的档位，用 smoothstep 平滑过渡，避免在零点附近突然跳变。
 *
 * 【当前接入情况】
 * deadzone_wheels() 在 app.c 的 MODE_ANGLE / MODE_SPEED 平衡模式下被调用，
 * 是正式控制链的一部分（早期版本曾漏接 MODE_SPEED，导致上电自动平衡时
 * 电机完全不动，已修复）。其余 kick_* 函数仅用于架空起转对比实验。
 *
 * 前两轮空载实验中，70‰ 是两轮都能重复起转的最小实测档。
 * 这里选择把 50‰ 提高到 70‰。这个映射仍需带载验证。
 */
#include "deadzone.h"
#include "car_config.h"
#include <math.h>

/* 00 · 架空斜坡的单次起转辅助。每次斜坡开始前已确认两轮停稳。
 * 200 ms 时基准约为 53‰。窗口只覆盖一个测速周期，之后立即恢复斜坡。
 * 任一轮已动时保留原指令，避免继续推快先转的轮子。 */
int16_t kick_trial_pwm(int16_t pwm, WheelSpeed speed, uint32_t elapsed_ms)
{
    if (elapsed_ms >= 200U && elapsed_ms < 250U && pwm >= 50 && pwm < 80 &&
        fabsf(speed.left_rps) < 0.03f && fabsf(speed.right_rps) < 0.03f)
    {
        return 80;
    }
    return pwm;
}

/* 01 · 三个分界点。上升段和下降段的端点斜率均为零。 */
_Static_assert(DZ_START >= 0 && DZ_START < DZ_PEAK && DZ_PEAK < DZ_END,
               "Check compensation breakpoints");
_Static_assert(DZ_END <= PWM_LIMIT && DZ_BOOST >= 0, "Check compensation limits");
/* 平滑函数的最大斜率是 1.5。退出段要足够宽，才能保证指令越大，输出不会反降。 */
_Static_assert(3 * DZ_BOOST <= 2 * (DZ_END - DZ_PEAK), "Nonmonotonic output");

/* 每个方向均须满足单调性约束。 */
#define VALID_BOOST(x) ((x) >= 0 && 3 * (x) <= 2 * (DZ_END - DZ_PEAK))
_Static_assert(VALID_BOOST(DZ_L_FWD) && VALID_BOOST(DZ_L_REV), "Left boost");
_Static_assert(VALID_BOOST(DZ_R_FWD) && VALID_BOOST(DZ_R_REV), "Right boost");

static float smoothstep(float t)
{
    return t * t * (3.0f - 2.0f * t);
}

/* 02 · 先对幅值计算，再还原方向。避免在零点突然跳到固定的起转占空比。 */
static int16_t compensate(int16_t pwm, int boost)
{
    /* 先提升到 32 位，最小的 int16_t 取绝对值也不会溢出。 */
    const int32_t magnitude = pwm < 0 ? -(int32_t)pwm : (int32_t)pwm;
    if (magnitude >= PWM_LIMIT)
    {
        return (int16_t)(pwm < 0 ? -PWM_LIMIT : PWM_LIMIT);
    }
    if (magnitude <= DZ_START || magnitude >= DZ_END)
    {
        return pwm;
    }

    /* t 从 0 逐渐增至 1，再减至 0。50‰ 时补偿最多，之后逐步退出。 */
    const float t = magnitude <= DZ_PEAK
                  ? (float)(magnitude - DZ_START) / (DZ_PEAK - DZ_START)
                  : (float)(DZ_END - magnitude) / (DZ_END - DZ_PEAK);
    const int32_t extra = (int32_t)(boost * smoothstep(t) + 0.5f);
    const int32_t corrected = magnitude + extra;
    return (int16_t)(pwm < 0 ? -corrected : corrected);
}

/* 03 · 同一条曲线，统一参数用于基准组，分轮参数用于候选组。 */
int16_t deadzone_apply(int16_t pwm)
{
    return compensate(pwm, DZ_BOOST);
}

MotorOutput deadzone_wheels(MotorOutput raw)
{
    return (MotorOutput){
        .left = compensate(raw.left, raw.left < 0 ? DZ_L_REV : DZ_L_FWD),
        .right = compensate(raw.right, raw.right < 0 ? DZ_R_REV : DZ_R_FWD)
    };
}

/* 04 · 正反交替实验专用。只给静止轮补偿，已转的轮子保持原指令。
 * 两轮都停时沿用双轮脉冲。单轮辅助最多多给 20‰，避免过大差速。 */
MotorOutput kick_independent(int16_t command, WheelSpeed speed, uint32_t elapsed_ms)
{
    MotorOutput out = {command, command};
    const int magnitude = command < 0 ? -(int)command : command;
    if (elapsed_ms < 200U || elapsed_ms >= 250U || magnitude < 50 || magnitude >= 80 ||
        !isfinite(speed.left_rps) || !isfinite(speed.right_rps))
    {
        return out;
    }
    const bool left = fabsf(speed.left_rps) < 0.03f;
    const bool right = fabsf(speed.right_rps) < 0.03f;
    const int target = left == right || magnitude >= 60 ? 80 : magnitude + 20;
    const int16_t pulse = (int16_t)(command < 0 ? -target : target);
    if (left) { out.left = pulse; }
    if (right) { out.right = pulse; }
    return out;
}
