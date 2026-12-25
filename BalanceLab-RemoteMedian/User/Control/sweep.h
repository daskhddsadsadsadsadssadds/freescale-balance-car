/** @file sweep.h  架空起转实验。一次只测一个档位，档位之间回零。 */
#ifndef BALANCE_SWEEP_H
#define BALANCE_SWEEP_H

#include "control.h"

#define SWEEP_STEPS 16U

/* 同一档的最后三个完整测速周期。单位为每秒千分之一转。 */
typedef struct
{
    int16_t pwm;          /* 左轮实际指令，原有等幅实验中两轮相同 */
    int16_t right_pwm;    /* 右轮实际指令 */
    int16_t left[3];
    int16_t right[3];
    uint16_t count;
} SweepRow;

typedef enum
{
    SWEEP_NONE, SWEEP_ACTIVE, SWEEP_DONE, SWEEP_CANCEL, SWEEP_LIMIT,
    SWEEP_TIMEOUT, SWEEP_MOVING, SWEEP_REVERSE,
    SWEEP_PITCH, SWEEP_ACCEL, SWEEP_RATE, SWEEP_LEFT, SWEEP_RIGHT,
    SWEEP_LEFT_LAG, SWEEP_RIGHT_LAG, SWEEP_BOTH_LAG,
    SWEEP_NO_SPEED, SWEEP_SKEW, SWEEP_TRAVEL
} SweepResult;

typedef enum
{
    SWEEP_NORMAL, SWEEP_RAW_COMP, SWEEP_PAIR, SWEEP_RESPONSE, SWEEP_ONSET, SWEEP_KICK, SWEEP_KICK_REV,
    SWEEP_ALTERNATE, SWEEP_INDEPENDENT, SWEEP_GROUND
} SweepProfile;

typedef struct
{
    /* 扫档表和姿态响应不会同时使用，复用同一块 RAM。 */
    union
    {
        SweepRow rows[SWEEP_STEPS];
        struct
        {
            MotorOutput previous;
            int direction;
            unsigned left;
            unsigned right;
            float travel; /* 落地短测中累计的轮端转数 */
        } tracking;
    };
    uint32_t result;
    uint32_t step;
    uint32_t started;
    uint32_t renewed;
    uint32_t changed;
    unsigned rest_samples;
    bool driving;
    SweepProfile profile; /* 上电及每次开始前默认使用普通扫档 */
} Sweep;

/** accepted 只在本周期从待机接受启动时为真。串口命令优先取消。 */
char sweep_signal(char command, uint32_t request, bool accepted);

/** 调用者必须先确认待机，随后每个控制周期调用一次。 */
void sweep_begin(Sweep *s, uint32_t now);
MotorOutput sweep_update(Sweep *s, const Attitude *pose, WheelSpeed speed,
                         bool speed_ready, uint32_t now, bool screen_ok, char command);
const char *sweep_status(const Sweep *s);

#endif
