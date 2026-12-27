#ifndef BALANCE_WHEEL_SYNC_H
#define BALANCE_WHEEL_SYNC_H
#include "control.h"

typedef struct
{
    int correction;
    unsigned remaining;
} WheelSync;

/** 每 10 ms 调用一次，fresh 表示本帧有新的编码器速度。 */
MotorOutput wheel_sync_step(WheelSync *state, const Controller *car,
                            const Attitude *pose, WheelSpeed wheels,
                            bool fresh, MotorOutput pwm);
#endif
