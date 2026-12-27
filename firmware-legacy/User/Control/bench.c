/**
 * @file    bench.c
 * @brief   架空检查前后倾斜时轮子的响应。只有本地确认后才会进入此流程。
 */
#include "bench.h"
#include "car_config.h"
#include "pid.h"
#include <math.h>

/* 01 · 倒计时和测试都用真实毫秒数，循环变慢也不会延长测试。 */
#define WAIT_MS         3000U
#define RUN_MS         10000U
#define BENCH_PWM        180   /* 180 千分比，即 18% */
#define BENCH_ANGLE     12.0f
#define BENCH_ACCEL     18.0f
#define BENCH_RATE      70.0f

void bench_begin(Bench *test, uint32_t now)
{
    *test = (Bench){.stage = BENCH_WAIT, .since_ms = now, .seconds = WAIT_MS / 1000U};
}

static MotorOutput finish(Bench *test, Controller *car, BenchStage result)
{
    *car = (Controller){0};
    test->stage = result;
    test->seconds = 0U;
    return (MotorOutput){0};
}

/* 02 · 本地倒计时期间始终零输出。未对中、车轮在转、收到串口字符都取消。
 * 倒计时结束还要由 control_command 复核原有启动条件。取消后不能自行重启。 */
MotorOutput bench_step(Bench *test, Controller *car, const Attitude *pose,
                       WheelSpeed speed, uint32_t now, bool screen_ok, char command)
{
    uint32_t elapsed = now - test->since_ms;
    if (!screen_ok || command != 0 || !isfinite(pose->angle_deg) ||
        !isfinite(pose->accel_deg) || !isfinite(pose->rate_dps) ||
        fabsf(pose->angle_deg) >= BENCH_ANGLE || fabsf(pose->accel_deg) >= BENCH_ACCEL ||
        fabsf(pose->rate_dps) >= BENCH_RATE)
    {
        return finish(test, car, BENCH_STOP);
    }

    if (test->stage == BENCH_WAIT)
    {
        if (car->mode != MODE_IDLE || fabsf(pose->angle_deg) > START_ANGLE_DEG ||
            fabsf(pose->accel_deg) > START_ANGLE_DEG || fabsf(pose->rate_dps) >= START_RATE_DPS ||
            fabsf(speed.left_rps) > 0.1f || fabsf(speed.right_rps) > 0.1f)
        {
            return finish(test, car, BENCH_STOP);
        }
        if (elapsed < WAIT_MS)
        {
            test->seconds = (WAIT_MS - elapsed + 999U) / 1000U;
            return (MotorOutput){0};
        }
        control_command(car, 'A', pose);
        test->stage = BENCH_RUN;
        test->since_ms = now;
        elapsed = 0U;
    }

    /* 03 · 仅给本次脱机角度环续期。串口启动的 A/B/C 仍由原通信超时处理。 */
    if (test->stage != BENCH_RUN || car->mode != MODE_ANGLE)
    {
        return finish(test, car, BENCH_STOP);
    }
    if (elapsed >= RUN_MS)
    {
        return finish(test, car, BENCH_DONE);
    }
    test->seconds = (RUN_MS - elapsed + 999U) / 1000U;
    control_command(car, 'H', pose);
    MotorOutput out = control_step(car, pose, speed, false);
    if (car->mode != MODE_ANGLE)
    {
        return finish(test, car, BENCH_STOP);
    }
    out.left = (int16_t)limit_symmetric(out.left, BENCH_PWM);
    out.right = (int16_t)limit_symmetric(out.right, BENCH_PWM);
    return out;
}

/* 04 · 给操作人留出回正时间。方向提示只改文字，不改变目标角。 */
const char *bench_hint(const Bench *test)
{
    if (test->stage == BENCH_WAIT)
    {
        return "HOLD STILL";
    }
    if (test->stage == BENCH_RUN)
    {
        if (test->seconds > 6U) { return "FORWARD 5 DEG"; }
        if (test->seconds > 5U) { return "UPRIGHT"; }
        if (test->seconds > 1U) { return "BACK 5 DEG"; }
        return "UPRIGHT";
    }
    return test->stage == BENCH_DONE ? "DONE" : "STOPPED";
}
