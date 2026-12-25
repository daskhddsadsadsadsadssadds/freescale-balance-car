#ifndef PID_STORE_H
#define PID_STORE_H
#include "gains.h"
bool pid_load(Gains *out);
bool pid_save(const Gains *src);
#endif
