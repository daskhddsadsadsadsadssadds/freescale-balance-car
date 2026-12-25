/**
 * @file    control.h
 * @brief   整车控制接口与状态。
 *
 * 每次先传入一条命令，再运行 control_step。所有控制计算都可以脱离单片机测试。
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
    float angle_i;           /* 直立环积分输出，千分比 */
    float last_speed;        /* 上次平均轮速，转/秒 */
    bool speed_valid;
    float speed_integral;   /* 速度环已经累加的角度修正，° */
    float turn_integral;    /* 转向环已经累加的差分修正，‰ */
    float damping_dps;      /* D 项专用，不参与姿态融合或抗推判断 */
    bool damping_valid;     /* 首帧直接使用实测值 */
    char tap;               /* 当前点动方向，0 表示静止 */
    int accel_sign[2];      /* 最近两帧超过启动角的加速度计方向，平稳帧为零 */
    bool confirm_shock;     /* 交替尖峰最多等一帧 */
    unsigned accel_hits;    /* 低两位记录最近两帧是否达到 15 度 */
    unsigned transient_ms;  /* 连续越界时间 */
    unsigned tap_ms;        /* 当前动作经过时间 */
    unsigned ease_ms;       /* 前后点动减缓提速的剩余时间 */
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
