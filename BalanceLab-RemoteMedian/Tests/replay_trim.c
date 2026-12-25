/**
 * @file    replay_trim.c
 * @brief   PC 实验：保持同一组姿态和角速度，仅改变机械零点，比较直立环指令。
 *
 * 这两组实车记录均在待机时采集。这里只调用 PD 和输出分配函数，
 * 不连接单片机，也不模拟启动条件、轮胎摩擦或车身受力。
 */
#include "loops.h"
#include "deadzone.h"
#include "car_config.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

/* 01 · 当天两次采集用的固件偏角，属于数据本身。修改当前配置时保留这两个数。 */
#define FIRST_TRIM_DEG   0.0f
#define RECHECK_TRIM_DEG 6.0f
#define HOLD_FROM_MS     10200U

static int pwm_magnitude(float angle, float rate)
{
    const Attitude pose = {.angle_deg = angle, .rate_dps = rate};
    const float demand = angle_loop(0.0f, &pose);
    const MotorOutput wheels = mix_wheels(demand, 0.0f);
    return abs(wheels.left);
}

/* 02 · 还原同一时刻的未扣偏角读数，再分别使用旧零点和当前配置重算。 */
static int replay(const char *path, float recorded_trim, unsigned expected)
{
    FILE *file = fopen(path, "r");
    char line[192];
    if (!file)
    {
        perror(path);
        return 1;
    }
    if (!fgets(line, sizeof(line), file))
    {
        fclose(file);
        return 1;
    }

    unsigned count = 0U;
    double before = 0.0;
    double after = 0.0;
    unsigned changed = 0U;
    int peak = 0;
    while (fgets(line, sizeof(line), file))
    {
        unsigned number, ms, tick, left, right;
        float pitch, rate, accel;
        if (sscanf(line, "%u,%u,%u,%f,%f,%f,%u,%u",
                   &number, &ms, &tick, &pitch, &rate, &accel, &left, &right) != 8 ||
            !isfinite(pitch) || !isfinite(rate))
        {
            fclose(file);
            return 1;
        }
        if (ms <= HOLD_FROM_MS)
        {
            continue;
        }
        const float raw = pitch + recorded_trim;
        before += pwm_magnitude(raw - FIRST_TRIM_DEG, rate);
        const int demand = pwm_magnitude(raw - PITCH_TRIM_DEG, rate);
        after += demand;
        if (demand > peak) { peak = demand; }
        /* 同一幅值测试正反两个方向，覆盖分轮补偿的全部四个参数。 */
        const int16_t pos = (int16_t)demand;
        const int16_t neg = (int16_t)-demand;
        const MotorOutput forward = deadzone_wheels((MotorOutput){pos, pos});
        const MotorOutput reverse = deadzone_wheels((MotorOutput){neg, neg});
        if (kick_trial_pwm(pos, (WheelSpeed){0}, 200U) != pos ||
            kick_trial_pwm(neg, (WheelSpeed){0}, 200U) != neg ||
            deadzone_apply(pos) != pos || forward.left != pos || forward.right != pos ||
            reverse.left != neg || reverse.right != neg)
        {
            ++changed;
        }
        ++count;
    }
    const int failed = ferror(file);
    fclose(file);
    if (failed || count == 0U || count != expected)
    {
        fprintf(stderr, "Invalid record count in %s: %u\n", path, count);
        return 1;
    }
    /* 先取每帧绝对值再求平均，正反向指令不会互相抵消。 */
    printf("%s  n=%u  mean |PWM| (per mille): %.3f -> %.3f\n",
           path, count, before / count, after / count);
    printf("  Static replay (uniform + split + kick): peak=%d per mille, changed=%u of %u\n", peak, changed, count);
    return 0;
}

int main(void)
{
    printf("Offline PD: Kp=%.2f Kd=%.2f trim=%.2f deg\n",
           ANGLE_KP, ANGLE_KD, PITCH_TRIM_DEG);
    return replay("../../Tests/Data/neutral-20261217.csv", FIRST_TRIM_DEG, 37U) ||
           replay("../../Tests/Data/recheck-20261217.csv", RECHECK_TRIM_DEG, 24U);
}
