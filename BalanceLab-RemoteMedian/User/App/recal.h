#pragma once
#include "control.h"
#include "car_config.h"

/* 上电与运行时共用采样区，避免额外占用 1500 字节 RAM。 */
extern ImuSample samples[CALIBRATION_SAMPLES];
typedef enum { CAL_OFF, CAL_PENDING, CAL_PASS, CAL_FAIL } CalResult;
#define RECAL_TIMEOUT_MS 6000U
void recal_begin(uint32_t now);
const char *recal_error(void);
void recal_cancel(void);
bool recal_active(void);
CalResult recal_step(Attitude *pose, ImuSample sample, WheelSpeed speed, uint32_t now);
