/* 独立主机测试。模拟连续采样，在第 104 帧触发保护。 */
#include <assert.h>
#include "../User/Board/imu_trace.c"
void imu_copy_axes(int16_t axes[6])
{
    for (int i = 0; i < 6; ++i) { axes[i] = (int16_t)(100 + i); }
}
int main(void)
{
    Attitude pose = {0};
    uint32_t start = UINT32_MAX - 550U;
    imu_trace_begin(start);
    for (unsigned i = 0; i < 240U; ++i)
    {
        pose.accel_deg = i == 103U ? -12.0f : 0.0f;
        int16_t pwm = (int16_t)(i == 102U ? -72 : 0);
        imu_trace_sample(start + i * 10U, &pose, pwm, pwm, i >= 103U ? 9U : 1U, i >= 103U);
    }
    assert(imu_count == 119U && !recording);
    for (unsigned i = 23U; i < 119U; ++i)
    {
        ImuFrame f = imu_frames[i % TRACE_SIZE];
        assert(f.ms == i * 10U && f.axes[5] == 105);
        assert(f.after_stop == (i > 103U) && f.result == (i >= 103U ? 9 : 1));
        assert(f.left == (i == 102U ? -72 : 0) && f.left == f.right);
        assert(f.accel_deg == (i == 103U ? -12.0f : 0.0f));
    }
    imu_trace_begin(0U);
    assert(imu_count == 0U && recording && tail == 0U);
    return 0;
}
