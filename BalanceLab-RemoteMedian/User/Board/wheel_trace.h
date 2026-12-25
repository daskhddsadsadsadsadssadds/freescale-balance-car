/** 架空实验的只读硬件快照，不改变电机或定时器配置。 */
#ifndef BALANCE_WHEEL_TRACE_H
#define BALANCE_WHEEL_TRACE_H

#include <stdint.h>

void wheel_trace_pd(uint16_t elapsed, int16_t left, int16_t right);
void wheel_trace_reset(void);
void wheel_trace_capture(uint16_t trial);

#endif
