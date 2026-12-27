#ifndef BALANCE_IMU_TRACE_H
#define BALANCE_IMU_TRACE_H
#include "control.h"
void speed_trace_sample(uint32_t now, const Controller *car, const Attitude *pose,
                        WheelSpeed wheels, MotorOutput pwm, bool fresh,
                        int8_t sync_delta, int8_t yaw_delta);
#endif
