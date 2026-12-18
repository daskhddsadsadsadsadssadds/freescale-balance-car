/**
 * @file    sweep.c
 * @brief   双轮架空起转实验，先正向再反向。每档都从静止开始。
 *
 * 扫档时不叠加平衡控制。独立响应实验读取实际姿态，输出限幅为 8%。
 */
#include "sweep.h"
#include "ground.h"
#include "deadzone.h"
#include "loops.h"
#include "car_config.h"
#include <math.h>

/* 01 · 正负各 8 档，单档动力最长约 350 ms。休息时等车轮确实停稳。 */
#define FIRST_PWM       50
#define STEP_PWM        10
#define ON_MS           350U
#define REST_MS         350U
#define MAX_REST_MS     900U
#define MAX_TOTAL_MS    15000U
#define LINK_MS         1000U

_Static_assert(FIRST_PWM + STEP_PWM * (SWEEP_STEPS / 2U - 1U) <= 120U, "Max duty 12%");
_Static_assert(PWM_LIMIT >= 120, "Check sweep against motor limit");

/* 架空响应记录保存在静态 RAM。每次测速保存一行，试验结束后由 ST-Link 读取。
 * 依次为毫秒、百分之一度、百分之一度/秒、原始指令、左右输出、左右千分之一转/秒。 */
static volatile int16_t response_log[200][8];
static volatile uint32_t response_count;

char sweep_signal(char command, uint32_t request, bool accepted)
{
    if (command != 0) { return 'X'; }
    if (accepted || request == 0U) { return 0; }
    /* 运行中只接受专用续期。重复启动、停机请求或未知值都取消当前实验。 */
    return request == 0x53575032U ? 'H' : 'X';
}

void sweep_begin(Sweep *s, uint32_t now)
{
    response_count = 0U;
    *s = (Sweep){.result = SWEEP_ACTIVE, .started = now, .renewed = now, .changed = now};
}

static MotorOutput stop(Sweep *s, SweepResult reason)
{
    s->result = reason;
    s->driving = false;
    return (MotorOutput){0};
}

/* 两对实验依次为基准、分轮、分轮、基准，减小先后次序的影响。 */
static bool split_slot(unsigned step)
{
    return step % 4U == 1U || step % 4U == 2U;
}

/* 02 · 停稳再给下一档。首次启动额外核对原有姿态启动条件。 */
static MotorOutput rest(Sweep *s, WheelSpeed v, bool fresh, uint32_t now)
{
    const uint32_t elapsed = now - s->changed;
    if (fresh)
    {
        const bool still = fabsf(v.left_rps) < 0.03f && fabsf(v.right_rps) < 0.03f;
        s->rest_samples = still ? s->rest_samples + 1U : 0U;
    }
    if (elapsed >= MAX_REST_MS)
    {
        return stop(s, SWEEP_MOVING);
    }
    if (elapsed < REST_MS || s->rest_samples < 3U)
    {
        return (MotorOutput){0};
    }
    const int slot = (int)(s->step % (SWEEP_STEPS / 2U));
    const int sign = s->step < SWEEP_STEPS / 2U ? 1 : -1;
    int16_t pwm = (int16_t)(sign * (FIRST_PWM + STEP_PWM * slot));
    if (s->profile == SWEEP_RAW_COMP)
    {
        /* 正负方向各四对。每对先给原指令，再从静止施加补偿后的指令。
         * 输入为 30、40、50、60‰，实际输出单独限制在 80‰ 以内。 */
        const int16_t raw = (int16_t)(sign * (30 + 10 * (slot / 2)));
        pwm = slot % 2 == 0 ? raw : deadzone_apply(raw);
        if (pwm > 80 || pwm < -80 || pwm * sign <= 0)
        {
            return stop(s, SWEEP_LIMIT);
        }
    }
    MotorOutput out = {pwm, pwm};
    if (s->profile == SWEEP_PAIR)
    {
        const int16_t raw = (int16_t)(sign * 50);
        const int16_t uniform = deadzone_apply(raw);
        out = split_slot(s->step) ? deadzone_wheels((MotorOutput){raw, raw})
                                  : (MotorOutput){uniform, uniform};
        if (out.left * sign <= 0 || out.right * sign <= 0 ||
            out.left * sign > 80 || out.right * sign > 80)
        {
            return stop(s, SWEEP_LIMIT);
        }
    }
    s->rows[s->step].pwm = out.left;
    s->rows[s->step].right_pwm = out.right;
    s->driving = true;
    s->changed = now;
    return out;
}

/* 测速来自刚结束的窗口。用上一控制周期的指令判断方向，
 * 只在收到新的轮速时计数，换向、降幅或恢复转动即重新计数。 */
static SweepResult check_tracking(Sweep *s, WheelSpeed speed)
{
    const MotorOutput prev = s->tracking.previous;
    const int dir = prev.left < 0 ? -1 : 1;
    const bool strong = prev.left * dir >= 70 && prev.right * dir >= 70;
    if (dir != s->tracking.direction)
    {
        s->tracking.left = 0U;
        s->tracking.right = 0U;
    }
    s->tracking.direction = dir;
    s->tracking.left = strong && speed.left_rps * dir < 0.03f ? s->tracking.left + 1U : 0U;
    s->tracking.right = strong && speed.right_rps * dir < 0.03f ? s->tracking.right + 1U : 0U;
    if (s->tracking.left >= 6U && s->tracking.right >= 6U) { return SWEEP_BOTH_LAG; }
    if (s->tracking.left >= 6U) { return SWEEP_LEFT_LAG; }
    if (s->tracking.right >= 6U) { return SWEEP_RIGHT_LAG; }
    return SWEEP_ACTIVE;
}

/* 架空检查补偿后的直立环。连续两帧轮速合格后接管，从接管起最多 9 秒。
 * 只用实际姿态计算 PD，目标角为零。沿用 sweep_update 的停机和通信保护。 */
static MotorOutput response(Sweep *s, const Attitude *pose, WheelSpeed v, bool fresh, uint32_t now)
{
    const uint32_t elapsed = now - s->started;
    const bool ground = s->profile == SWEEP_GROUND;
    if (ground)
    {
        const SweepResult reason = ground_check(s, pose, v, fresh, now);
        if (reason != SWEEP_ACTIVE) { return stop(s, reason); }
        if (!s->driving) { return (MotorOutput){0}; }
    }
    else if (s->driving && now - s->changed >= 9000U)
    {
        return stop(s, SWEEP_DONE);
    }
    if (!s->driving)
    {
        if (fabsf(pose->angle_deg) > 1.5f || fabsf(pose->rate_dps) > 6.0f ||
            fabsf(v.left_rps) > 0.05f || fabsf(v.right_rps) > 0.05f)
        {
            return stop(s, SWEEP_LIMIT);
        }
        /* 第一帧可能包含启动前的轮速。第二帧才覆盖一整个测速周期。
         * 等待时每 10 ms 仍检查姿态，缺帧或超时就取消本次请求。 */
        const uint32_t period = CONTROL_MS * SPEED_DIVIDER;
        if (elapsed > 2U * period || (!fresh && elapsed == 2U * period))
        {
            return stop(s, SWEEP_NO_SPEED);
        }
        if (!fresh) { return (MotorOutput){0}; }
        if (++s->rest_samples < 2U) { return (MotorOutput){0}; }
        s->changed = now; /* 单独记录接管时刻，提前启动不会延长动力时间。 */
        s->driving = true;
    }
    if (fabsf(pose->angle_deg) >= 6.0f) { return stop(s, SWEEP_PITCH); }
    if (fabsf(pose->rate_dps) >= 35.0f) { return stop(s, SWEEP_RATE); }
    float demand = angle_loop(0.0f, pose);
#ifdef GROUND_KD1
    /* 仅落地对比使用 Kp=30、Kd=1。角速度单位为度每秒，不再除以周期。
     * 第 2 轮：Kp 25→30，加大回正力度，解决「反应慢/站不住往下坠」。 */
    if (ground) { demand = 30.0f * pose->angle_deg + 1.0f * pose->rate_dps; }
#elif defined(GROUND_KP25)
    /* 基准版只替换比例项，保留原角速度阻尼。 */
    if (ground) { demand += (25.0f - ANGLE_KP) * pose->angle_deg; }
#endif
    const MotorOutput raw = mix_wheels(demand, 0.0f);
    /* 架空沿用分轮补偿。落地先计算等幅基准，保留原始指令供回读。 */
    MotorOutput out = ground ? raw : deadzone_wheels(raw);
#ifdef GROUND_DZ
    if (ground)
    {
        out.left = ground_compensate(raw.left);
        out.right = ground_compensate(raw.right);
    }
#endif
    const int16_t cap = ground ? GROUND_PWM : 80;
    if (out.left > cap) { out.left = cap; }
    if (out.left < -cap) { out.left = (int16_t)-cap; }
    if (out.right > cap) { out.right = cap; }
    if (out.right < -cap) { out.right = (int16_t)-cap; }
#ifdef GROUND_FEEDBACK
    if (ground)
    {
        /* 先处理本帧保护，避免多等一个测速周期。架空模式保留原有检查。 */
        if (fresh)
        {
            const SweepResult reason = check_tracking(s, v);
            if (reason != SWEEP_ACTIVE) { return stop(s, reason); }
        }
        out = ground_feedback(s, out, v);
    }
#endif
    if (fresh && response_count < 200U)
    {
        volatile int16_t *line = response_log[response_count];
        line[0] = (int16_t)elapsed;
        line[1] = (int16_t)(pose->angle_deg * 100.0f);
        line[2] = (int16_t)(pose->rate_dps * 100.0f);
        line[3] = raw.left;
        line[4] = out.left;
        line[5] = out.right;
        line[6] = (int16_t)(v.left_rps * 1000.0f);
        line[7] = (int16_t)(v.right_rps * 1000.0f);
        ++response_count;
    }
#ifdef GROUND_FEEDBACK
    if (fresh && !ground)
#else
    if (fresh)
#endif
    {
        const SweepResult reason = check_tracking(s, v);
        if (reason != SWEEP_ACTIVE) { return stop(s, reason); }
    }
    s->tracking.previous = out;
    return out;
}

/* 默认正转，反转仅由独立请求进入。每组从静止开始，直接给 80‰ 或用 300 ms 线性升至 80‰。
 * 每次通电窗口 600 ms。测速周期边界对齐起点，便于比较起转时刻。 */
static MotorOutput onset_trial(Sweep *s, WheelSpeed v, bool fresh, uint32_t now)
{
    /* KICK 组与对照均为同一斜坡。两组只改变短脉冲是否允许。 */
    /* 交替模式下每次都允许短脉冲。step 从 0 开始，偶数正转，奇数反转。
     * 即使切换了目标方向，也必须通过下方的连续三帧停稳检查才允许输出。 */
    const bool independent = s->profile == SWEEP_INDEPENDENT;
    const bool alternate = s->profile == SWEEP_ALTERNATE || independent;
    const bool reverse = s->profile == SWEEP_KICK_REV || (alternate && s->step % 2U != 0U);
    const int sign = reverse ? -1 : 1;
    const bool compare = s->profile == SWEEP_KICK || s->profile == SWEEP_KICK_REV;
    const bool kick = alternate || (compare && split_slot(s->step));
    const bool ramp = alternate || compare || split_slot(s->step);
    uint32_t elapsed = now - s->changed;
    if (!s->driving)
    {
        if (elapsed >= MAX_REST_MS) { return stop(s, SWEEP_MOVING); }
        if (!fresh) { return (MotorOutput){0}; }
        const bool still = fabsf(v.left_rps) < 0.03f && fabsf(v.right_rps) < 0.03f;
        s->rest_samples = still ? s->rest_samples + 1U : 0U;
        if (elapsed < REST_MS || s->rest_samples < 3U) { return (MotorOutput){0}; }
        s->changed = now;
        s->driving = true;
        elapsed = 0U;
    }
    if (sign * v.left_rps < -0.1f || sign * v.right_rps < -0.1f) { return stop(s, SWEEP_REVERSE); }

    /* 轮速对应刚过去的时间窗，故记录上一个控制周期的指令。 */
    SweepRow *row = &s->rows[s->step];
    if (fresh && elapsed > 0U)
    {
        if (response_count >= 200U) { return stop(s, SWEEP_LIMIT); }
        volatile int16_t *line = response_log[response_count];
        line[0] = (int16_t)(now - s->started);
        line[1] = (int16_t)(s->step + 1U);
        line[2] = independent ? 3 : (kick ? 2 : (ramp ? 1 : 0));
        line[3] = (int16_t)elapsed;
        line[4] = row->pwm;
        line[5] = row->right_pwm;
        line[6] = (int16_t)(v.left_rps * 1000.0f);
        line[7] = (int16_t)(v.right_rps * 1000.0f);
        ++response_count;
    }
    if (elapsed >= 600U)
    {
        s->changed = now;
        s->rest_samples = 0U;
        ++s->step;
        return stop(s, s->step >= 8U ? SWEEP_DONE : SWEEP_ACTIVE);
    }
    const int16_t pwm = (int16_t)(ramp && elapsed < 300U ? elapsed * 80U / 300U : 80U);
    /* 用幅值计算补偿，最后统一加方向。记录保留带符号的指令和轮速。 */
    if (independent)
    {
        const MotorOutput out = kick_independent((int16_t)(sign * pwm), v, elapsed);
        const int diff = out.left - out.right;
        if (out.left * sign < 0 || out.right * sign < 0 || out.left * sign > 80 ||
            out.right * sign > 80 || diff < -20 || diff > 20)
        {
            return stop(s, SWEEP_LIMIT);
        }
        row->pwm = out.left;
        row->right_pwm = out.right;
        return out;
    }
    const int16_t actual = (int16_t)(sign * (kick ? kick_trial_pwm(pwm, v, elapsed) : pwm));
    row->pwm = actual;
    row->right_pwm = actual;
    return (MotorOutput){actual, actual};
}

/* 03 · 每 10 ms 一次。屏幕离线、方向异常、超时或姿态越界都结束整轮。 */
MotorOutput sweep_update(Sweep *s, const Attitude *pose, WheelSpeed speed,
                         bool speed_ready, uint32_t now, bool screen_ok, char command)
{
    if (s->result != SWEEP_ACTIVE || s->step >= SWEEP_STEPS)
    {
        return (MotorOutput){0};
    }
    if (!screen_ok || (command != 0 && command != 'H'))
    {
        return stop(s, SWEEP_CANCEL);
    }
    const uint32_t link_ms = s->profile == SWEEP_GROUND ? GROUND_LINK_MS : LINK_MS;
    if (now - s->started >= MAX_TOTAL_MS || now - s->renewed >= link_ms)
    {
        return stop(s, SWEEP_TIMEOUT);
    }
    if (command == 'H')
    {
        s->renewed = now;
    }

    const bool starting = s->step == 0U && !s->driving;
    if (!isfinite(pose->angle_deg) || !isfinite(pose->accel_deg) ||
        !isfinite(pose->rate_dps) || !isfinite(speed.left_rps) || !isfinite(speed.right_rps))
    {
        return stop(s, SWEEP_LIMIT);
    }
    /* 单独记录首个触发项，停机后即使车架回正也能追查原因。 */
    if (fabsf(pose->angle_deg) > (starting ? START_ANGLE_DEG : 9.0f))
    {
        return stop(s, SWEEP_PITCH);
    }
    if (fabsf(pose->accel_deg) > (starting ? START_ANGLE_DEG : 15.0f) &&
        !ground_is_shock(pose))
    {
        return stop(s, SWEEP_ACCEL);
    }
    if (fabsf(pose->rate_dps) >= (starting ? START_RATE_DPS : 45.0f))
    {
        return stop(s, SWEEP_RATE);
    }
    if (fabsf(speed.left_rps) > 1.2f) { return stop(s, SWEEP_LEFT); }
    if (fabsf(speed.right_rps) > 1.2f) { return stop(s, SWEEP_RIGHT); }
    if (s->profile == SWEEP_RESPONSE || s->profile == SWEEP_GROUND)
    {
        return response(s, pose, speed, speed_ready, now);
    }
    if (s->profile == SWEEP_ONSET || s->profile == SWEEP_KICK ||
        s->profile == SWEEP_KICK_REV || s->profile == SWEEP_ALTERNATE ||
        s->profile == SWEEP_INDEPENDENT)
    {
        return onset_trial(s, speed, speed_ready, now);
    }
    if (!s->driving)
    {
        return rest(s, speed, speed_ready, now);
    }

    /* 04 · 保留每档最后三次轮速。样本数由采样节拍决定，不依赖电脑轮询。 */
    SweepRow *row = &s->rows[s->step];
    const uint32_t elapsed = now - s->changed;
    if (speed_ready && elapsed >= 100U)
    {
        const float dir = row->pwm > 0 ? 1.0f : -1.0f;
        if (speed.left_rps * dir < -0.1f || speed.right_rps * dir < -0.1f)
        {
            return stop(s, SWEEP_REVERSE);
        }
        for (unsigned i = 0; i < 2U; ++i)
        {
            row->left[i] = row->left[i + 1U];
            row->right[i] = row->right[i + 1U];
        }
        row->left[2] = (int16_t)(speed.left_rps * 1000.0f);
        row->right[2] = (int16_t)(speed.right_rps * 1000.0f);
        ++row->count;
    }
    if (elapsed >= ON_MS)
    {
        s->driving = false;
        s->changed = now;
        s->rest_samples = 0U;
        ++s->step;
        return stop(s, s->step == SWEEP_STEPS ? SWEEP_DONE : SWEEP_ACTIVE);
    }
    return (MotorOutput){row->pwm, row->right_pwm};
}

const char *sweep_status(const Sweep *s)
{
    switch (s->result)
    {
        case SWEEP_ACTIVE:
            if (!s->driving) { return "WAIT"; }
            if (s->profile == SWEEP_INDEPENDENT) { return s->step % 2U ? "IND REV" : "IND FWD"; }
            if (s->profile == SWEEP_ALTERNATE) { return s->step % 2U ? "ALT REV" : "ALT FWD"; }
            if (s->profile == SWEEP_KICK_REV) { return split_slot(s->step) ? "REV KICK" : "REV RAMP"; }
            if (s->profile == SWEEP_KICK) { return split_slot(s->step) ? "KICK" : "RAMP"; }
            if (s->profile == SWEEP_ONSET) { return split_slot(s->step) ? "RAMP" : "STEP"; }
            if (s->profile == SWEEP_GROUND) { return "GROUND PD"; }
            if (s->profile == SWEEP_RESPONSE) { return "PD TEST"; }
            if (s->profile == SWEEP_PAIR) { return split_slot(s->step) ? "SPLIT" : "SAME"; }
            if (s->profile == SWEEP_NORMAL) { return "PULSE"; }
            return s->step % 2U == 0U ? "RAW" : "COMP";
        case SWEEP_DONE:    return "TEST DONE";
        case SWEEP_CANCEL:  return "CANCEL";
        case SWEEP_LIMIT:   return "BAD DATA";
        case SWEEP_PITCH:   return "PITCH LIMIT";
        case SWEEP_ACCEL:   return "ACC LIMIT";
        case SWEEP_RATE:    return "RATE LIMIT";
        case SWEEP_LEFT:    return "LEFT FAST";
        case SWEEP_RIGHT:   return "RIGHT FAST";
        case SWEEP_NO_SPEED: return "SPEED STALE";
        case SWEEP_TRAVEL:   return "TRAVEL";
        case SWEEP_SKEW:     return "SPEED DIFF";
        case SWEEP_LEFT_LAG:  return "LEFT LAG";
        case SWEEP_RIGHT_LAG: return "RIGHT LAG";
        case SWEEP_BOTH_LAG:  return "BOTH LAG";
        case SWEEP_TIMEOUT: return "LINK/TIME";
        case SWEEP_MOVING:  return "ROLLING";
        case SWEEP_REVERSE: return "REVERSE";
        default:            return "OK";
    }
}
