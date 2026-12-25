/**
 * @file    recal.c
 * @brief   SAVE 参数后触发的「运行时重新标定」状态机。
 *
 * 上电时 app.c 已经做了一次标定（calibrate）。但蓝牙 SAVE 改变了参数后，如果
 * 车已经跑了很久、温度变化，原来的陀螺仪零偏可能不再准确。所以 SAVE 成功后
 * 会调用 recal_begin 进入这个状态机：一边继续跑控制，一边重新采集 150 帧静止
 * 样本，全部合格才提交新零偏，然后自动回到双环平衡。
 *
 * 它和上电标定的区别：
 *   - 上电标定是「阻塞式」的（HAL_Delay 死等），发生在开定时器之前；
 *   - 这个是「非阻塞」的，每 10ms 被 run_control 调一次 recal_step，边跑边采，
 *     所以可以发生在运行中，不会打断控制周期。
 */
#include "recal.h"
#include <math.h>

ImuSample samples[CALIBRATION_SAMPLES];
static unsigned count;
static bool active;
static uint32_t started;
static const char *reason;

void recal_begin(uint32_t now)
{
    count = 0;
    started = now;
    reason = "TIMEOUT";
    active = true;
}

void recal_cancel(void) { active = false; }
bool recal_active(void) { return active; }
const char *recal_error(void) { return reason; }

static CalResult fail(const char *why)
{
    reason = why;
    active = false;
    return CAL_FAIL;
}

/* 轻微晃动只清空连续样本，绝不延长本次 SAVE 的启动期限。 */
static CalResult restart_window(const char *why)
{
    reason = why;
    count = 0;
    return CAL_PENDING;
}

CalResult recal_step(Attitude *pose, ImuSample sample, WheelSpeed speed, uint32_t now)
{
    if (!active) { return CAL_OFF; }
    if (now - started >= RECAL_TIMEOUT_MS) { return fail(reason); }
    if (!isfinite(pose->rate_dps) || !isfinite(pose->roll_rate) ||
        !isfinite(pose->yaw_dps) || !isfinite(speed.left_rps) || !isfinite(speed.right_rps))
    {
        return fail("DATA");
    }
    if (fabsf(speed.left_rps) > 0.03f || fabsf(speed.right_rps) > 0.03f)
    {
        return fail("WHEEL");
    }
    const float rate = fmaxf(fabsf(pose->rate_dps),
                             fmaxf(fabsf(pose->roll_rate), fabsf(pose->yaw_dps)));
    if (rate > 10.0f) { return fail("FAST"); }
    if (!control_ready(pose)) { return fail("TILT"); }
    if (rate > 3.0f) { return restart_window("TIMEOUT GYRO"); }
    if (count && fabsf((float)sample.ay - samples[0].ay) > 400.0f)
    {
        return restart_window("TIMEOUT ACCEL");
    }

    /* 保留原静止条件及整段校验，只在连续 150 帧全部合格后提交零偏。 */
    samples[count++] = sample;
    if (count < CALIBRATION_SAMPLES) { return CAL_PENDING; }
    Attitude candidate;
    if (!attitude_calibrate(&candidate, samples, count)) { return fail("IMU"); }
    if (!control_ready(&candidate)) { return fail("TILT"); }
    *pose = candidate;
    active = false;
    reason = "TX BUSY";
    return CAL_PASS;
}
