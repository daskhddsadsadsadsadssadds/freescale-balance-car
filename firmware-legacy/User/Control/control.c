/**
 * @file    control.c
 * @brief   控制主流程。决定什么时候计算，具体公式见 loops.c。
 *
 * 每次调用只推进一个控制周期。姿态每次都更新，轮速按分频结果更新。
 */
#include "control.h"
#include "car_config.h"
#include "loops.h"
#include "pid.h"
#include <math.h>

/* 00 · 启动条件：接近竖直、角速度足够小。串口 A/B/C 与上电自动恢复共用。 */
bool control_ready(const Attitude *pose)
{
    return fabsf(pose->angle_deg) <= START_ANGLE_DEG &&
           fabsf(pose->accel_deg) <= START_ANGLE_DEG &&
           fabsf(pose->rate_dps) < START_RATE_DPS;
}

/* 01 · 检查无效姿态和倾倒 ------------------------------------- */
/* 上电自主平衡版：去掉通信超时（silence_ms）停机条件，车无需串口心跳也能
 * 持续平衡，只保留真实倾倒保护。 */
static bool must_stop(const Controller *car, const Attitude *pose)
{
    (void)car;
    return !isfinite(pose->angle_deg) || !isfinite(pose->rate_dps) ||
           fabsf(pose->angle_deg) >= STOP_ANGLE_DEG ||
           fabsf(pose->accel_deg) >= STOP_ACCEL_DEG;
}

/* 02 · 上电自动平衡版的倾倒保护：退回待机而非锁死，扶正后自动恢复。
 * 硬件故障仍由 app.c 的 halt() 锁死，这里的越界只是「运行保护」，
 * 属于可恢复状态。退回 IDLE 时清空积分与目标，避免沿用倾倒前的修正量。 */
MotorOutput control_step(Controller *car, const Attitude *pose, WheelSpeed wheels,
                         bool speed_ready)
{
    /* 待机时仍能查看姿态和轮速，但本函数绝不会给出非零指令。 */
    if (car->mode != MODE_ANGLE && car->mode != MODE_SPEED && car->mode != MODE_TURN)
    {
        return (MotorOutput){0};
    }

    car->silence_ms += CONTROL_MS;
    if (must_stop(car, pose))
    {
        /* 丢弃旧目标和积分，退回待机停止输出。自动平衡模式下由应用层
         * 在扶正后重新进入 MODE_ANGLE，无需复位。 */
        *car = (Controller){.mode = MODE_IDLE};
        return (MotorOutput){0};
    }

    /* 速度和转向只在新轮速到达时积分一次。其余四个周期沿用上次的结果。 */
    if (speed_ready && car->mode != MODE_ANGLE)
    {
        car->target_deg = speed_loop(car->target_rps, wheels, &car->speed_integral);
        if (car->mode == MODE_TURN)
        {
            car->diff_pwm = turn_loop(car->target_diff_rps, wheels, &car->turn_integral);
        }
    }

    /* 直立环始终按最快的控制周期运行。A 模式下，目标角和差分均保持 0；
     * B/C 模式下目标角由速度外环给定。 */
    const float common = angle_loop(car->target_deg, pose);

    /* 横滚阻尼：两轮平衡车在横滚（左右）方向天然不稳定，仅靠俯仰环无法
     * 纠正。用横滚角速度产生差速，车往一侧横滚时两轮反向修正，抑制左右
     * 大幅摆动。转向环（C 模式）的差速与横滚阻尼叠加。 */
    const float roll_diff = ROLL_DAMP_GAIN * pose->roll_rate;
    return mix_wheels(common, car->diff_pwm + roll_diff);
}
