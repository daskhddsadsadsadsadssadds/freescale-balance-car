/** 落地诊断只读传感器缓存，不参与电机控制。 */
#ifndef BALANCE_IMU_TRACE_H
#define BALANCE_IMU_TRACE_H
#include "attitude.h"

void imu_trace_begin(uint32_t now);
void imu_trace_sample(uint32_t now, const Attitude *pose, int16_t left, int16_t right,
                      uint32_t result, bool finished);
#endif
