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
    /* =========================================================================
     * 由加速度计重力方向求俯仰角（重力角 / accel_deg）：
     *
     * IMU 竖装：X 轴竖直朝上，俯仰绕 Z 轴。车身前倾时，重力在 Y 轴的分量
     * 发生变化，因此用 atan2f(ay, ax) 求重力方向与 X 轴的夹角。
     *
     *   angle = -atan2(ay, ax) * (180/π) - PITCH_TRIM_DEG
     *
     *   - atan2f 返回弧度，乘 DEG_PER_RAD 转成度；
     *   - 负号：前倾时 Y 轴读数减小，需要取反使「前倾为正」；
     *   - PITCH_TRIM_DEG：减去一个固定基准，把物理零位对齐到控制零点
     *     （姿态角 0 点）。这是粗基准，真实平衡点由速度环积分自动收敛。
     *
     * 这个角度只是「重力方向角」，在车静止/匀速时准确；加速时会混入
     * 运动加速度，产生误差，所以不能单独用作姿态，必须和陀螺仪积分做
     * 互补滤波（见 attitude_update）。
     * ======================================================================= */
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
                        .roll_bias = gy_sum / (float)count,
                        .angle_deg = mean, .accel_deg = mean};
    return true;
}


/* 03 · 运行阶段，角速度积分与互补滤波 ----------------------------------- */
bool attitude_update(Attitude *state, ImuSample sample)
{
    /* 全零、俯仰轴投影消失、陀螺仪接近满量程时，不再相信本次姿态。 */
    if ((sample.ax == 0 && sample.ay == 0) || fabsf((float)sample.gz) > 32500.0f)
    {
        return false;
    }
    state->accel_deg = pitch_deg(sample);
    state->rate_dps = PITCH_GYRO_SIGN * (sample.gz - state->bias_raw) / GYRO_LSB_PER_DPS;
    /* 横滚角速度，供转向环做横滚阻尼。符号由实车左右方向验证。 */
    state->roll_rate = (sample.gy - state->roll_bias) / GYRO_LSB_PER_DPS;

    /* =========================================================================
     * 互补滤波（Complementary Filter）原理：
     *
     * 两个独立的姿态信息来源各有缺陷：
     *   - 陀螺仪角速度积分：短时精确、响应快，但会随零偏漂移长期发散；
     *   - 加速度计重力方向：长期无漂移，但受振动/平移干扰，短时噪声大。
     *
     * 互补滤波取两者之长：以角速度积分作为「预测」，再用重力角按固定比例
     * 修正漂移，等价于「高通取陀螺、低通取加速度」的融合：
     *
     *   angle = (1 - W) * 预测角  +  W * 重力角
     *         = 预测角 + W * (重力角 - 预测角)
     *
     * 其中 W = ACCEL_WEIGHT = 0.02，含义是「每次用重力方向修正预测误差的 2%」。
     * W 越大，重力角权重越高、响应越快但噪声越大；W 越小，越平滑但漂移修正越慢。
     *
     * 例：上次角度 0°，角速度 10°/s；10 ms 后预测 0.10°。
     * 若重力角仍为 0°，按 2% 权重拉回 0.002°，得到 0.098°。
     * ======================================================================= */
    const float predicted = state->angle_deg + state->rate_dps * CONTROL_DT;
    state->angle_deg = predicted + ACCEL_WEIGHT * (state->accel_deg - predicted);
    return isfinite(state->angle_deg);
}
