#ifndef BALANCE_TUNE_H
#define BALANCE_TUNE_H
#include "control.h"
#define TUNE_SAVED 1
#define REPLY_SIZE 144
void tune_init(void);
void drive_history(char key, unsigned elapsed, const Controller *car,
                   const Attitude *pose, WheelSpeed wheels, MotorOutput previous);
void tune_record_drive(const char *report);
bool tune_stream(void);
char tune_line(char *line, char *out, Controller *car, bool idle, bool busy);
#endif
