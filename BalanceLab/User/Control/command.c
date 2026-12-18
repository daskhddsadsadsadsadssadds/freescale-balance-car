/**
 * @file    command.c
 * @brief   串口单字符命令与控制模式切换。
 *
 * 本文件只更新控制状态，不读串口、不写电机。中断收字节的代码在 Board/console.c。
 */
#include "control.h"
#include "car_config.h"
#include <math.h>

/* 01 · 接近竖直且角速度足够小，才接受启动命令 ----------------------------- */
static bool ready_to_start(const Attitude *pose)
{
    return control_ready(pose);
}

/* 02 · 正常运行中只接受当前模式支持的目标 -------------------------------- */
static bool update_target(Controller *car, char command)
{
    switch (command)
    {
        case 'H':
            return true;        /* 心跳只续期，保留上次运动目标 */
        case '0':
            car->target_rps = 0.0f;
            car->target_diff_rps = 0.0f;
            return true;        /* 仍在平衡，电机可以继续修正角度 */
        case 'W':
        case 'S':
            if (car->mode == MODE_ANGLE)
            {
                return false;
            }
            car->target_rps = (command == 'W') ? COMMAND_RPS : -COMMAND_RPS;
            return true;
        case 'L':
        case 'R':
            if (car->mode != MODE_TURN)
            {
                return false;
            }
            /* 左轮快于右轮时差速为正，小车向右转。 */
            car->target_diff_rps = (command == 'R') ? COMMAND_RPS : -COMMAND_RPS;
            return true;
        default:
            return false;
    }
}

/* 03 · X 优先处理；切换实验模式必须先回待机 ------------------------------- */
void control_command(Controller *car, char command, const Attitude *pose)
{
    if (command == 'X')
    {
        /* 同时清掉两个积分，避免下次启动时沿用旧的修正量。 */
        *car = (Controller){0};
        return;
    }
    if (car->mode == MODE_IDLE)
    {
        if (ready_to_start(pose))
        {
            switch (command)
            {
                case 'A': car->mode = MODE_ANGLE; break;
                case 'B': car->mode = MODE_SPEED; break;
                case 'C': car->mode = MODE_TURN; break;
                default: break;
            }
        }
        return;
    }

    /* 无效字符、无命令或故障状态都不能重置超时计数。 */
    if (car->mode != MODE_FAULT && update_target(car, command))
    {
        car->silence_ms = 0U;
    }
}
