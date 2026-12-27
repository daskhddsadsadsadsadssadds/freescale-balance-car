/**
 * @file    loops.c
 * @brief   三环计算。建议按速度环 → 直立环 → 转向环 → 电机分配的顺序阅读。
 *
 * 约定：向前运动、车身前倾均为正。左轮快于右轮时差速为正。
 *
 * 【本文件四大函数的职责与调用关系】
 *
 *   speed_loop(target_rps, wheels, &integral)  ──▶ 输出 target_deg（目标倾角）
 *        │  速度环 PI：把「平均轮速」锁到目标，抑制前进漂移
 *        ▼
 *   angle_loop(target_deg, pose)  ──▶ 输出 common（两轮公共 PWM）
 *        │  直立环 PD：让车身跟踪目标倾角，这是「站得住」的核心
 *        ▼
 *   turn_loop(target_diff_rps, wheels, &integral) ──▶ 输出 diff_pwm（差速 PWM）
 *        │  转向环 PI：把「左右轮速之差」锁到目标，实现转向
 *        ▼
 *   mix_wheels(common, diff_pwm) ──▶ 输出 MotorOutput（最终左右轮 PWM）
 *        左轮 = common + diff/2，右轮 = common - diff/2
 *
 * 调用频率：angle_loop 每 10ms（内环最快），speed_loop / turn_loop 每 50ms
 * （外环较慢，因为轮速采样需要累计计数才有意义）。
 */
#include "loops.h"
#include "car_config.h"
#include "pid.h"

/* 01 · 速度外环 PI，每 50 ms 更新 --------------------------------------- */
float speed_loop(float target_rps, WheelSpeed wheels, float *integral)
{
    /* 两轮的平均速度代表前进速度。原地转向时，两轮反向且等速，平均值为 0。 */
    const float average = (wheels.left_rps + wheels.right_rps) * 0.5f;
    const float error = target_rps - average;

    /* 车速偏慢时给一个小的前倾目标，由直立环去跟踪这个角度。 */
    return pi_step(error, SPEED_KP, SPEED_KI, SPEED_DT, MAX_LEAN_DEG, integral);
}

/* 02 · 直立内环 PD，每 10 ms 更新 --------------------------------------- */
float angle_loop(float target_deg, const Attitude *pose)
{
    /* 车身比目标更向前倾，轮子要向前追赶重心，所以这里用实际角减目标角。 */
    const float proportional = ANGLE_KP * (pose->angle_deg - target_deg);

    /* 阻尼项符号由实车验证：正号（+Kd*rate）在 Kp=45 时能稳定平衡，
     * 只表现为前后来回动；改成负号后出现左右大幅震荡。故保持正号。 */
    const float damping = ANGLE_KD * pose->rate_dps;
    return proportional + damping;
}

/* 03 · 转向环 PI，每 50 ms 更新，仅 C 模式启用 --------------------------- */
float turn_loop(float target_diff_rps, WheelSpeed wheels, float *integral)
{
    /* 反馈是左右轮速之差，无法从这个量直接得到车头的绝对朝向。 */
    const float difference = wheels.left_rps - wheels.right_rps;
    const float error = target_diff_rps - difference;
    return pi_step(error, TURN_KP, TURN_KI, SPEED_DT, MAX_DIFFERENCE, integral);
}

/* 04 · 分配左右轮输出，每 10 ms 执行 ------------------------------------ */
MotorOutput mix_wheels(float common_pwm, float diff_pwm)
{
    /* 差分只分一半给每侧。公共量 80、差分 20，得到左 90 和右 70。
     * 单轮触及上限后，实际指令平均值和差值可能都与期望不同。 */
    const float half = 0.5f * diff_pwm;
    return (MotorOutput){
        .left = (int16_t)limit_symmetric(common_pwm + half, PWM_LIMIT),
        .right = (int16_t)limit_symmetric(common_pwm - half, PWM_LIMIT)
    };
}
