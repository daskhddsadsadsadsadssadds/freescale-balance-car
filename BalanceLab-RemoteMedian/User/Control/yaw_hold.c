/**
 * @file    yaw_hold.c
 * @brief   偏航（原地自转）阻尼，抑制车身绕竖直轴的无意转动。
 *
 * 两轮车在原地平衡时，如果左右轮因为摩擦/装配差异转速略有不同，车会慢慢
 * 自转（偏航）。MPU6050 竖装时，GX 轴读出这个偏航角速度 yaw_dps。
 *
 * 本模块只做「阻尼」——车转得越快，越反向加一点差速把它拉住；车一停就
 * 立即退出。它不累计航向角、不追赶旧方向，所以不会像航向锁定那样在车被
 * 推一下后「记忆」一个要追回去的方向。
 *
 * 注意它和 wheel_sync.c（轮速同步）是「叠加」关系：两者共用每轮 SYNC_LIMIT
 * 的总额度，先做同步、再做偏航阻尼，最终保证不改变两轮平均输出。
 */
#include "yaw_hold.h"
#include "car_config.h"
#include <math.h>
#include <stdlib.h>

/* 只对当前偏航角速度做阻尼，不保留上一帧偏差。 */
MotorOutput yaw_hold(const Controller *car, const Attitude *pose,
                     MotorOutput base, MotorOutput synced)
{
    const float rate = pose->yaw_dps;
    /* 只在「原地静止平衡」时生效：速度模式、无差速目标、无前进目标，
     * 且倾角/俯仰角速度/偏航角速度都不大。行进或转向时交给转向环，不干预。 */
    if (car->mode != MODE_SPEED || car->target_diff_rps != 0.0f || car->target_rps != 0.0f ||
        !(fabsf(pose->angle_deg) < PUSH_MIN_DEG) ||
        !(fabsf(pose->rate_dps) < PUSH_MIN_DPS) || !(fabsf(rate) < 40.0f))
    {

        return synced;
    }

    /* 偏航角速度太小时（<0.35°/s）当作零，避免噪声导致电机反复微动。 */
    const float active = fabsf(rate) < 0.35f ? 0.0f : rate;

    /* 两轮指令方向不一致（例如一正一负正在原地转）时不叠加，交给转向环。 */
    if (base.left * base.right <= 0) { return synced; }

    /* 同步和偏航共用每轮 6‰ 总额度，保持原始平均输出及方向。
     * 思路：先算出 wheel_sync 已经用掉多少（synced - base），再往上叠加
     * 偏航阻尼量（YAW_RATE_GAIN * 角速度，限幅 ±YAW_LIMIT），最后整体限到
     * ±SYNC_LIMIT。左轮加 delta、右轮减 delta，两轮平均值不变。 */
    const int yaw = (int)roundf(YAW_RATE_GAIN * active);
    int delta = synced.left - base.left;
    delta += yaw > YAW_LIMIT ? YAW_LIMIT : (yaw < -YAW_LIMIT ? -YAW_LIMIT : yaw);
    if (delta > SYNC_LIMIT) { delta = SYNC_LIMIT; }
    if (delta < -SYNC_LIMIT) { delta = -SYNC_LIMIT; }
    const int left = base.left + delta;
    const int right = base.right - delta;
    /* 若修正后某轮方向被翻转或超出限幅，放弃本次修正，保持原输出。 */
    if (left * base.left <= 0 || right * base.right <= 0 ||
        abs(left) > PWM_LIMIT || abs(right) > PWM_LIMIT) { return synced; }
    return (MotorOutput){(int16_t)left, (int16_t)right};
}
