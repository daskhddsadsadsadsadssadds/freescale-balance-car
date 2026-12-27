/**
 * @file    scheduler.h
 * @brief   任务节拍与控制超时检查。
 *
 * TIM4 中断记录时间，主循环决定何时运行。禁止在中断内进行串口打印或 I²C 读取。
 */
#ifndef BALANCE_SCHEDULER_H
#define BALANCE_SCHEDULER_H

#include <stdbool.h>

bool scheduler_start(void);
bool scheduler_overrun(void);
bool scheduler_control_due(void);
bool scheduler_speed_due(void);
bool scheduler_report_due(void);

/** 仅在本周期成功更新电机指令后调用，作为控制任务仍在工作的依据。 */
void scheduler_control_done(void);

#endif /* BALANCE_SCHEDULER_H */
