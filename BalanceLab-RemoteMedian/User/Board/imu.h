/**
 * @file    imu.h
 * @brief   MPU6050 / MPU6500 总线接口。
 *
 * 本层只提供原始采样，滤波与校准见 Control/attitude.c。
 */
#ifndef BALANCE_IMU_H
#define BALANCE_IMU_H

#include "attitude.h"

/** 核对器件编号并设置量程，仅在启动时调用。 */
bool imu_start(void);

/** 读取同一帧中的 AX、AY、GZ。失败时返回 false，调用方不得沿用旧数据驱动电机。 */
bool imu_read(ImuSample *sample);

/** 复制最近一次成功读出的六轴数据，不发起新的总线事务。 */
void imu_copy_axes(int16_t axes[6]);

#endif /* BALANCE_IMU_H */
