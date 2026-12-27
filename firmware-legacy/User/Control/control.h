/**
 * @file    control.h
 * @brief   整车控制接口与状态。
 *
 * 每次先传入一条命令，再运行 control_step。所有控制计算都可以脱离单片机测试。
 *
 * 【控制模式状态机】
 *   MODE_IDLE ──A/B/C 命令──▶ MODE_ANGLE / MODE_SPEED / MODE_TURN
 *   任一运行模式 ──倾倒(must_stop)──▶ MODE_IDLE（可扶正自动恢复）
 *   任一运行模式 ──硬件故障(halt)──▶ MODE_FAULT（锁死，需复位）
 *
 *   - MODE_ANGLE：只跑直立环（内环），车会以一个前倾角匀速前进。
 *   - MODE_SPEED：直立环 + 速度环（把平均速度锁 0，车停在原地）。上电自动平衡进入此模式。
 *   - MODE_TURN ：再加转向环，支持差速转向（可前进+转向同时）。
 *   - MODE_FAULT：硬件故障锁死，只保留遥测，必须排除故障后复位。
 *   - MODE_SWEEP：仅 ST-Link 架空起转测试用，正常控制不涉及。
 */
#ifndef BALANCE_CONTROL_H
#define BALANCE_CONTROL_H

#include "attitude.h"
#include "wheel_speed.h"

/* 01 · 枚举值也用于串口 m 字段，调试时按数字查状态。 */
typedef enum
{
    MODE_IDLE  = 0,    /* 待机，继续采样但输出为零 */
    MODE_ANGLE = 1,    /* A：只运行直立环 */
    MODE_SPEED = 2,    /* B：增加速度外环 */
    MODE_TURN  = 3,    /* C：再增加差速转向 */
    MODE_FAULT = 4,    /* 保护停机，硬件故障由应用层锁定 */
    MODE_SWEEP = 5     /* 仅用于 ST-Link 架空起转测试 */
} ControlMode;

/* 02 · 两个有符号千分比。正负号决定方向，绝对值决定占空比。 */
typedef struct
{
    int16_t left;
    int16_t right;
} MotorOutput;

/* 03 · 控制器保留的历史量。整结构清零即回到待机。 */
typedef struct
{
    ControlMode mode;
    float target_rps;       /* 希望的左右平均速度，转/秒 */
    float target_diff_rps;  /* 希望的左速减右速，转/秒 */
    float target_deg;       /* 外环给直立环的目标角，° */
    float diff_pwm;         /* 转向环给两轮的指令差，‰ */
    float speed_integral;   /* 速度环已经累加的角度修正，° */
    float turn_integral;    /* 转向环已经累加的差分修正，‰ */
    unsigned silence_ms;    /* 距上次有效续期累计的控制时间，ms */
} Controller;

/** 处理单个字符。无命令时传 0，字符 '0' 表示把运动目标归零。 */
void control_command(Controller *car, char command, const Attitude *pose);

/** 每 CONTROL_MS 调用一次。只有拿到新轮速时才把 speed_ready 置为 true。 */
MotorOutput control_step(Controller *car, const Attitude *pose, WheelSpeed wheels,
                         bool speed_ready);

/** 姿态是否足够平稳，可以安全启动直立环。供串口命令与上电自动恢复共用。 */
bool control_ready(const Attitude *pose);

#endif /* BALANCE_CONTROL_H */
