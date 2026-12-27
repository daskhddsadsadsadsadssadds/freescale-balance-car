/** 每 10 ms 留下同一控制周期的数据。只用 RAM，不额外访问 I2C。 */
#include "imu_trace.h"
#include "imu.h"

enum { TRACE_SIZE = 96, AFTER_STOP = 15 };
typedef struct
{
    uint16_t ms;
    uint8_t result;
    uint8_t after_stop;
    int16_t axes[6];  /* AX、AY、AZ、GX、GY、GZ */
    float accel_deg;
    float angle_deg;
    float rate_dps;
    int16_t left;     /* 本帧采样后发出的控制指令，单位为千分比 */
    int16_t right;
} ImuFrame;

_Static_assert(sizeof(ImuFrame) == 32U, "Check ST-Link decoder");
static volatile ImuFrame imu_frames[TRACE_SIZE];
static volatile uint32_t imu_count;
static uint32_t origin;
static unsigned tail;
static bool recording;

void imu_trace_begin(uint32_t now)
{
    origin = now;
    imu_count = 0U;
    tail = 0U;
    recording = true;
}

void imu_trace_sample(uint32_t now, const Attitude *pose, int16_t left, int16_t right,
                      uint32_t result, bool finished)
{
    if (!recording) { return; }
    /* 环形保存最近 96 帧。第 n 帧从 0 开始，存放在 n % 96。 */
    ImuFrame frame = {.ms = (uint16_t)(now - origin), .result = (uint8_t)result,
                      .after_stop = tail != 0U, .accel_deg = pose->accel_deg,
                      .angle_deg = pose->angle_deg, .rate_dps = pose->rate_dps,
                      .left = left, .right = right};
    imu_copy_axes(frame.axes);
    imu_frames[imu_count % TRACE_SIZE] = frame;
    ++imu_count;

    /* 停机帧本身保留，再记录 150 ms，观察重力角是否回落。 */
    if (tail != 0U)
    {
        if (--tail == 0U) { recording = false; }
    }
    else if (finished) { tail = AFTER_STOP; }
}
