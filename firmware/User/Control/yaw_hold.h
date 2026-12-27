#ifndef BALANCE_YAW_HOLD_H
#define BALANCE_YAW_HOLD_H
#include "control.h"
MotorOutput yaw_hold(const Controller *car, const Attitude *pose,
                     MotorOutput base, MotorOutput synced);
#endif
