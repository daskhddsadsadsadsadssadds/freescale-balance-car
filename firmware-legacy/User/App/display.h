/**
 * @file    display.h
 * @brief   屏幕只读控制结果，不参与控制计算。
 */
#ifndef BALANCE_DISPLAY_H
#define BALANCE_DISPLAY_H

#include "control.h"
#include "bench.h"

void display_confirm(void);

void display_start(void);
void display_fault(const char *reason);
void display_update(ControlMode mode, const Attitude *pose, WheelSpeed speed,
                    MotorOutput output, const char *fault, const Bench *test);

#endif /* BALANCE_DISPLAY_H */
