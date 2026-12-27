/* 诊断版专用。复用原 IMU 实验缓存空间，仅记录已发出的指令。 */
#include "imu_trace.h"
#include "car_config.h"
#include <math.h>

typedef struct
{
    uint16_t ms, fresh;
    int16_t angle, rate, target, integral;  /* 角度 x1000，角速度 x10 */
    int16_t left, right;                   /* 轮端每秒转数 x1000 */
    int16_t pwm_left, pwm_right;           /* 补偿后千分比 */
    int16_t yaw_rate; /* 左转为正，单位 0.01 度/秒 */
    int8_t sync_delta, yaw_delta; /* 左轮实际增量，右轮取反，单位千分比 */
} TraceFrame;
_Static_assert(sizeof(TraceFrame) == 24, "trace format");
volatile TraceFrame speed_frames[200];
volatile uint32_t speed_count;
static uint32_t warmup;

static int16_t scaled(float value, float scale)
{
    float x = value * scale;
    if (!isfinite(x)) { return INT16_MIN; }
    if (x > 32767.0f) { return 32767; }
    if (x < -32767.0f) { return -32767; }
    return (int16_t)(x + (x < 0.0f ? -0.5f : 0.5f));
}

void speed_trace_sample(uint32_t now, const Controller *car, const Attitude *pose,
                        WheelSpeed wheels, MotorOutput pwm, bool fresh,
                        int8_t sync_delta, int8_t yaw_delta)
{
    if (speed_count >= 200U) { return; }
    if (car->mode != MODE_SPEED || car->target_rps != 0.0f)
    {
        warmup = 0U;
        speed_count = 0U;
        return;
    }
    if (warmup < 5000U / CONTROL_MS) { ++warmup; return; }
    speed_frames[speed_count] = (TraceFrame){
        (uint16_t)now, (uint16_t)fresh,
        scaled(pose->angle_deg, 1000), scaled(pose->rate_dps, 10),
        scaled(car->target_deg, 1000), scaled(car->speed_integral, 1000),
        scaled(wheels.left_rps, 1000), scaled(wheels.right_rps, 1000),
        pwm.left, pwm.right, scaled(pose->yaw_dps, 100), sync_delta, yaw_delta
    };
    ++speed_count;
}
