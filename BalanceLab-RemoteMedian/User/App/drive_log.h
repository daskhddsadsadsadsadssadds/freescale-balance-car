#ifndef DRIVE_LOG_H
#define DRIVE_LOG_H
#include <stdint.h>
void drive_log_axes(const int16_t axes[6]);
/* 仅记录实际启动的前后动作。所有接口只写 RAM，不触发串口或电机操作。 */
void drive_log_begin(char key, float pitch);
void drive_log_sample(unsigned ms, float pitch, float turns);
void drive_log_end(const char *reason, unsigned tick, float accel, float rate);
void drive_log_fault(const char *reason, unsigned tick);
#endif

