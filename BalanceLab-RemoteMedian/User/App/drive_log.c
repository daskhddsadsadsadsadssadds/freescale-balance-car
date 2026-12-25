/**
 * @file    drive_log.c
 * @brief   行进批次记录：把最近 10 次前进/后退的关键数据留在 RAM 里。
 *
 * 为什么要这个模块？调试蓝牙遥控时，光靠串口一行 END 回执只能看最后一次，
 * 没法统计「这 10 次前进平均走了多久、为什么提前结束」。所以这里在 RAM 里
 * 保留一个 10 条的环形批次 `drive_batch`，每条（Trial）记录时长、净转数、
 * 起始/最大倾角、结束原因、退出帧加速度角与角速度。
 *
 * 记录不写 Flash（断电即丢），由电脑通过 ST-Link 连续读两次、校验一致后导出
 * JSON/Markdown 做统计。为了读端可靠，每条只有「动作结束时」才覆盖，进行中
 * 的槽位会被读端拒绝。
 *
 * 三种入口：drive_log_begin 开始一条、drive_log_sample 每周期更新、drive_log_end
 * 结束提交；硬件故障由 halt 调 drive_log_fault 单独记一个时间戳。
 */
#include "drive_log.h"
#include <stdint.h>
#include <math.h>

typedef struct {
    float turns;             /* 与 END 共用带符号净转数，保留小数精度 */
    uint16_t ms;
    int16_t initial, peak;   /* 起始倾角、全程最大绝对倾角，单位 0.1 度 */
    char key;
    char reason[13];         /* 最多 12 字符，结尾保留零 */
    uint32_t end_tick; /* 上电毫秒，含回绕 */
    int16_t accel10, rate10; /* 退出帧加速度估算角、角速度。硬件故障时无有效帧 */
} Trial;
typedef struct {
    uint32_t tag, total, active;
    Trial rows[10];
    uint32_t fault_tick;
    uint8_t phase; /* 0 正常，1 动作中锁定，2 动作外锁定 */
    char fault[13];
    uint16_t reserved;
    /* 和 rows 共用槽号。动作中 active 为 1，读端拒绝未完成的快照。 */
    struct {
        uint32_t count;
        int16_t axes[8][4]; /* AX、AY、AZ、GZ，最近八帧，保留原始符号 */
    } raw[10];
} Batch;
_Static_assert(sizeof(Trial)==32 && sizeof(Batch)==1032, "drive log layout");
static volatile Batch drive_batch;
static Trial pending;

void drive_log_begin(char key, float pitch)
{
    if (drive_batch.active || (key!='W' && key!='S')) { return; }
    drive_batch.tag=0x42415433U;
    drive_batch.active=1;
    drive_batch.raw[drive_batch.total % 10U].count = 0;
    pending=(Trial){.key=key,.initial=(int16_t)(pitch*10.0f),
                    .peak=(int16_t)(fabsf(pitch)*10.0f)};
}

void drive_log_axes(const int16_t axes[6])
{
    if (!drive_batch.active) { return; }
    const unsigned slot = drive_batch.total % 10U;
    const unsigned n = drive_batch.raw[slot].count;
    volatile int16_t *frame = drive_batch.raw[slot].axes[n % 8U];
    frame[0] = axes[0];
    frame[1] = axes[1];
    frame[2] = axes[2];
    frame[3] = axes[5];
    drive_batch.raw[slot].count = n + 1U;
}

void drive_log_sample(unsigned ms, float pitch, float turns)
{
    if (!drive_batch.active) { return; }
    pending.ms=(uint16_t)ms;
    pending.turns=turns;
    const int16_t current=(int16_t)(fabsf(pitch)*10.0f);
    if (current>pending.peak) { pending.peak=current; }
}

void drive_log_end(const char *reason, unsigned tick, float accel, float rate)
{
    if (!drive_batch.active) { return; }
    for (unsigned i=0; i<sizeof(pending.reason)-1 && reason[i]; ++i)
    {
        pending.reason[i]=reason[i];
    }
    pending.end_tick=tick;
    pending.accel10=(int16_t)(accel*10.0f);
    pending.rate10=(int16_t)(rate*10.0f);
    /* 结束后才覆盖最旧记录。读端连续核对两份快照，并拒绝进行中的动作。 */
    const uint32_t n=drive_batch.total;
    drive_batch.rows[n%10U]=pending;
    drive_batch.total=n+1U;
    drive_batch.active=0;
}

/* 由 halt 在关闭 PWM 后调用，记录首次硬件故障，不重写已结束的动作。 */
void drive_log_fault(const char *reason, unsigned tick)
{
    if (drive_batch.phase) { return; }
    drive_batch.tag=0x42415433U;
    drive_batch.fault_tick=tick;
    for (unsigned i=0; i<sizeof(drive_batch.fault)-1 && reason[i]; ++i)
    {
        drive_batch.fault[i]=reason[i];
    }
    drive_batch.phase=drive_batch.active ? 1U : 2U;
    drive_log_end(reason,tick,0,0);
}

