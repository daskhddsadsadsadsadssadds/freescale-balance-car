/**
 * @file    attitude.c
 * @brief   竖装 IMU 的俯仰角解算，输入为 AX、AY、GZ。
 *
 * 量程与 Board/imu.c 的寄存器写入保持一致。更换安装方向时同时复核角度和角速度。
 */
#include "attitude.h"
#include "car_config.h"
#include <math.h>

/* 01 · 传感器量程与单位换算 --------------------------------------------- */
#define DEG_PER_RAD          57.2957795f
#define GYRO_LSB_PER_DPS     131.0f  /* ±250 度/秒 */
#define ACCEL_LSB_PER_G      16384.0f /* ±2 g */

static float pitch_deg(ImuSample sample)
{
    /* X 轴竖直朝上，前倾时 Y 轴读数减小。atan2f 返回弧度，乘 180/π 后得到度。 */
    return -atan2f((float)sample.ay, (float)sample.ax) * DEG_PER_RAD - PITCH_TRIM_DEG;
}

/* 02 · 静止标定，估算陀螺仪零偏 ----------------------------------------- */
#define CAL_WINDOW          8U     /* 每次滑动一帧，比较短时间内的重力方向 */
#define CAL_SPAN_DEG        5.0f   /* 最低与最高窗口均值之差，放宽以容忍轻微晃动 */
#define CAL_STD_DEG         2.0f   /* 整段角度标准差上限，放宽以容忍轻微晃动 */

bool attitude_calibrate(Attitude *state, const ImuSample *samples, unsigned count)
{
    if (count == 0U)
    {
        return false;
    }

    /* 单帧容易受振动干扰。以连续 8 帧的均值检查缓慢倾斜，不依赖第一帧的角度。
     * 若传入的样本不足一个窗口，直接比较每一帧，不能只看一个均值。 */
    const unsigned width = count >= CAL_WINDOW ? CAL_WINDOW : 1U;
    float history[CAL_WINDOW] = {0};
    float window_sum = 0.0f;
    float lowest = INFINITY;
    float highest = -INFINITY;
    float gyro_sum = 0.0f;
    float gy_sum = 0.0f;
    float gx_sum = 0.0f;
    float mean = 0.0f;
    float squared_deviations = 0.0f;

    for (unsigned i = 0; i < count; ++i)
    {
        const ImuSample s = samples[i];
        const float angle = pitch_deg(s);

        /* 先逐帧检查安装姿态和角速度。放宽阈值：只排除明显侧放、大角度倾斜
         * 或快速转动，轻微晃动不再拒绝，避免上电标定被小幅抖动卡住。 */
        if (fabsf(s.ax / ACCEL_LSB_PER_G - 1.0f) > 0.25f ||
            fabsf(angle) > 15.0f || fabsf((float)s.gz) > 30.0f * GYRO_LSB_PER_DPS ||
            fabsf((float)s.gz - samples[0].gz) > 10.0f * GYRO_LSB_PER_DPS)
        {
            return false;
        }

        /* 每来一帧就替换最早的角度。全程跟踪窗口均值的范围。 */
        const unsigned slot = i % width;
        window_sum += angle - history[slot];
        history[slot] = angle;
        if (i + 1U >= width)
        {
            const float average = window_sum / (float)width;
            lowest = fminf(lowest, average);
            highest = fmaxf(highest, average);
            if (highest - lowest > CAL_SPAN_DEG)
            {
                return false;
            }
        }

        /* 在线计算角度均值与离差平方和。正负交替的快速抖动也要检测。 */
        const float delta = angle - mean;
        mean += delta / (float)(i + 1U);
        squared_deviations += delta * (angle - mean);
        gyro_sum += s.gz;
        gy_sum += s.gy;
        /* 转动中不接受标定，防止将转速当作零偏。 */
        if (fabsf((float)s.gx) > 1310.0f ||
            fabsf((float)s.gx - samples[0].gx) > 393.0f) { return false; }
        gx_sum += s.gx;
    }

    if (squared_deviations / (float)count > CAL_STD_DEG * CAL_STD_DEG)
    {
        return false;
    }

    /* 全部检查通过后才写入结果。角度零点固定为 PITCH_TRIM_DEG，标定后
     * angle_deg 取标定位置的原始角（约 -PITCH_TRIM_DEG），启动时与重力角
     * 一致、无瞬态冲击。真实平衡点由速度环积分自动收敛到目标角。
     * 同时记录横滚陀螺仪零偏（gy），供横滚阻尼扣除静止漂移。 */
    *state = (Attitude){.bias_raw = gyro_sum / (float)count,
                        .yaw_bias = gx_sum / (float)count,
                        .roll_bias = gy_sum / (float)count,
                        .angle_deg = mean, .accel_deg = mean};
    return true;
}


/* 03 · 运行阶段，角速度积分与互补滤波 ----------------------------------- */
bool attitude_update(Attitude *state, ImuSample sample)
{
    return attitude_update_motion(state, sample, false);
}

/* 只处理融合修正量。原始加速度估算角继续用于保护、日志和暂停提速。 */
static float motion_median(Attitude *state, bool enabled)
{
    const float raw = state->accel_deg;
    if (!enabled)
    {
        state->recent_count = 0U;
        return raw;
    }
    const float a = state->recent_accel[0];
    const float b = state->recent_accel[1];
    state->recent_accel[0] = b;
    state->recent_accel[1] = raw;
    if (state->recent_count < 2U)
    {
        ++state->recent_count;
        return raw;
    }
    /* 把新值限制在前两帧之间，得到三个有符号读数的中值。 */
    return fmaxf(fminf(a,b), fminf(raw,fmaxf(a,b)));
}

bool attitude_update_motion(Attitude *state, ImuSample sample, bool driving)
{
    /* 全零、俯仰轴投影消失、陀螺仪接近满量程时，不再相信本次姿态。 */
    if ((sample.ax == 0 && sample.ay == 0) || fabsf((float)sample.gz) > 32500.0f)
    {
        return false;
    }
    state->accel_deg = pitch_deg(sample);
    state->rate_dps = PITCH_GYRO_SIGN * (sample.gz - state->bias_raw) / GYRO_LSB_PER_DPS;
    /* 横滚角速度，供转向环做横滚阻尼。符号由实车左右方向验证。 */
    state->yaw_dps = (sample.gx - state->yaw_bias) / GYRO_LSB_PER_DPS;
    state->roll_rate = (sample.gy - state->roll_bias) / GYRO_LSB_PER_DPS;

    /* 先用角速度预测，再用重力方向修正漂移。权重越大，修正越快。 */
    /* 例：上次角度 0°，角速度 10°/s；10 ms 后预测 0.10°。
     * 若重力角仍为 0°，按 2% 权重拉回 0.002°，得到 0.098°。 */
    const float predicted = state->angle_deg + state->rate_dps * CONTROL_DT;
    const bool filter = driving && fabsf(predicted) < DRIVE_HOLD_ANGLE &&
                        fabsf(state->rate_dps) < DRIVE_HOLD_RATE;
    /* 中值角始终计算一次并保存，供 command.c 的行进点动判定使用。
     * filter 为真时是三帧中值（抑制平移加速度尖峰）；为假时历史清空、
     * 退回原始角，保证真实倾倒（角速度/倾角超限）仍走原始保护路径。 */
    const float median_accel = motion_median(state, filter);
    state->accel_med_deg = median_accel;
    float correction = median_accel - predicted;
    /* 平移和震动会干扰重力方向。仅在低倾角、低角速度的行进段，
     * 限制单次重力修正。陀螺积分不变，原始 accel_deg 仍交给保护判断。 */
    if (filter)
    {
        correction = fmaxf(-DRIVE_INNOVATION_DEG, fminf(DRIVE_INNOVATION_DEG, correction));
    }
    state->angle_deg = predicted + ACCEL_WEIGHT * correction;
    return isfinite(state->angle_deg);
}


