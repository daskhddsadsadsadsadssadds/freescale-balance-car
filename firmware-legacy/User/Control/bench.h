/** @file bench.h  脱机架空短测。只接受一次本地确认，不启动速度环和转向环。 */
#ifndef BALANCE_BENCH_H
#define BALANCE_BENCH_H

#include "control.h"

typedef enum { BENCH_OFF, BENCH_WAIT, BENCH_RUN, BENCH_DONE, BENCH_STOP } BenchStage;
typedef struct
{
    BenchStage stage;
    uint32_t since_ms;
    unsigned seconds;
} Bench;

void bench_begin(Bench *test, uint32_t now);
MotorOutput bench_step(Bench *test, Controller *car, const Attitude *pose,
                       WheelSpeed speed, uint32_t now, bool screen_ok, char command);
const char *bench_hint(const Bench *test);

#endif
