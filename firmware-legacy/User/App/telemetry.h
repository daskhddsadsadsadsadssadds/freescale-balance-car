/**
 * @file    telemetry.h
 * @brief   调试数据上报接口。
 *
 * 只读取当前缓存，不重新采样，也不改变控制参数。
 */
#ifndef BALANCE_TELEMETRY_H
#define BALANCE_TELEMETRY_H

#include "control.h"

/** 尝试发送一行运行状态，串口忙时略过本次。 */
void telemetry_report(const Controller *car, const Attitude *pose, WheelSpeed speed,
                      MotorOutput output, const char *fault);

#endif /* BALANCE_TELEMETRY_H */
