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
#include "gains.h"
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

/* 偏离和倒下速度都明显才逐渐加力。回正时立即退出，不保存额外积分。 */
static float push_assist(const Controller *car, const Attitude *pose)
{
    if (car->mode != MODE_SPEED || car->target_rps != 0.0f)
    {
        return 0.0f;
    }

    const float angle = pose->angle_deg;
    const float rate = pose->rate_dps;
    const float error = angle - car->target_deg;
    /* 车身远离竖直，且直立环也要求向该侧追赶。 */
    if (angle * rate <= 0.0f || error * rate <= 0.0f)
    {
        return 0.0f;
    }

    const float tilt = (fabsf(angle) - PUSH_MIN_DEG) / (PUSH_FULL_DEG - PUSH_MIN_DEG);
    const float speed = (fabsf(rate) - PUSH_MIN_DPS) / (PUSH_FULL_DPS - PUSH_MIN_DPS);
    if (tilt <= 0.0f || speed <= 0.0f)
    {
        return 0.0f;
    }

    const float extra = PUSH_MAX_PWM * fminf(tilt, 1.0f) * fminf(speed, 1.0f);
    return rate > 0.0f ? extra : -extra;
}

/* 车身已经沿命令方向倾斜但轮子还未跟上时，适当提前追赶。
 * 不强制电机起转，不改变速度目标，不在反向建立倾角阶段加固定偏置。 */
static float catch_start(const Controller *car, const Attitude *pose, WheelSpeed wheels)
{
    if (car->mode != MODE_SPEED || (car->tap != 'W' && car->tap != 'S') ||
        car->tap_ms >= CATCH_END_MS || gains.v[A_KD] <= 0.0f) { return 0.0f; }

    const float sign = car->tap == 'W' ? 1.0f : -1.0f;
    const float lean = sign * pose->angle_deg;
    const float rate = sign * pose->rate_dps;
    const float speed = 0.5f * (wheels.left_rps + wheels.right_rps);
    const float gap = sign * (car->target_rps - speed);
    if (!(sign * car->target_deg > 0 && lean > 0.6f && rate > 8.0f &&
          gap > 0 && fabsf(wheels.left_rps) < CATCH_WHEEL_RPS &&
          fabsf(wheels.right_rps) < CATCH_WHEEL_RPS)) { return 0.0f; }

    const float time_gain = fminf(1.0f, (CATCH_END_MS - car->tap_ms) / (float)CATCH_FADE_MS);
    const float wheel_gain = 1.0f - fmaxf(fabsf(wheels.left_rps), fabsf(wheels.right_rps)) / CATCH_WHEEL_RPS;
    const float gain = time_gain * wheel_gain * fminf(1.0f, gap / 0.20f) *
                       fminf(1.0f, (lean - 0.6f) / 0.9f);
    return sign * gain * fminf(CATCH_MAX_PWM, gains.v[A_KD] * (rate - 8.0f));
}

/* 仅在原地速度模式平滑 D 项。快速倾倒立即退出，避免延迟抗推和回正。 */
static float damping_rate(Controller *car, float raw)
{
    if (car->mode != MODE_SPEED || car->target_rps != 0.0f ||
        fabsf(raw) >= PUSH_MIN_DPS)
    {
        car->damping_valid = false;
        return raw;
    }
    if (car->damping_valid)
    {
        car->damping_dps = D_RATE_ALPHA * raw +
                           (1.0f - D_RATE_ALPHA) * car->damping_dps;
    }
    else
    {
        car->damping_dps = raw;
        car->damping_valid = true;
    }
    return car->damping_dps;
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
        car->damping_valid = false;
        return (MotorOutput){0};
    }

    car->silence_ms += CONTROL_MS;
    if (must_stop(car, pose))
    {
        /* 丢弃旧目标和积分，退回待机停止输出。自动平衡模式下由应用层
         * 在扶正后重新进入 MODE_ANGLE，无需复位。 */
        *car = (Controller){.mode = MODE_IDLE};
        car->damping_valid = false;
        return (MotorOutput){0};
    }

    /* 速度和转向只在新轮速到达时积分一次。其余四个周期沿用上次的结果。 */
    if (speed_ready && car->mode != MODE_ANGLE)
    {
        /* 速度微分取测量值的负变化率，改变目标时不会产生微分冲击。 */
        const float speed = (wheels.left_rps + wheels.right_rps) * 0.5f;
        const float d = car->speed_valid ?
            gains.v[S_KD] * (car->last_speed - speed) / SPEED_DT : 0.0f;
        car->last_speed = speed;
        car->speed_valid = true;
        const float previous_i = car->speed_integral;
        const float pi = speed_loop(car->target_rps, wheels, &car->speed_integral);
        const float target = pi + limit_symmetric(d, 2.0f);
        if (fabsf(target)>MAX_LEAN_DEG && target*(car->target_rps-speed)>0)
        {
            car->speed_integral = previous_i;
        }
        float requested = limit_symmetric(target, MAX_LEAN_DEG);
        if (car->tap == 'W' || car->tap == 'S')
        {
            /* 只限制向前进方向加深倾斜。减小倾角、反向制动和直立环仍即时响应。
             * 切换方向时从零起算，避免把上一周期的反向制动继续带入。 */
            const float sign = car->tap == 'W' ? 1.0f : -1.0f;
            /* 原先目标角继续增大，会抵消直立环已有的追赶力。
             * 只暂停同向加深，仍允许回正、制动和积分回退。 */
            const bool wait_for_wheels =
                car->mode == MODE_SPEED && car->tap_ms < CATCH_END_MS &&
                sign * car->target_rps > 0.0f &&
                sign * car->target_deg >= FOLLOW_LEAN_DEG &&
                sign * pose->angle_deg >= FOLLOW_LEAN_DEG &&
                sign * pose->rate_dps >= FOLLOW_RATE_DPS &&
                fabsf(wheels.left_rps) < FOLLOW_SLOW_RPS &&
                fabsf(wheels.right_rps) < FOLLOW_SLOW_RPS;
            /* 轮子已转但追不上目标时，减小每次增加的倾角，避免追赶力突然下降。
             * 只限制同向增长，沿用下方的积分回退。原有起步暂停优先。 */
            const bool lagging =
                car->mode == MODE_SPEED && sign * speed >= FOLLOW_SLOW_RPS &&
                sign * (car->target_rps - speed) >= TRACK_GAP_RPS &&
                sign * car->target_deg >= FOLLOW_LEAN_DEG &&
                sign * pose->angle_deg >= FOLLOW_LEAN_DEG;
            float step = lagging ? TRACK_LEAN_STEP_DEG : DRIVE_LEAN_STEP_DEG;
            /* 与速度目标共用波动计时。车身已超过目标角、车轮还没追上时，
             * 暂时把同向倾角增量减半。目标回退和制动仍直接通过。 */
            if (lagging && car->ease_ms > 0U &&
                sign * (pose->angle_deg - car->target_deg) > 0.0f)
            {
                step *= 0.5f;
            }
            if (wait_for_wheels) { step = 0.0f; }
            const float ceiling = fmaxf(0.0f, sign * car->target_deg) + step;
            if (sign * requested > ceiling)
            {
                requested = sign * ceiling;
                if (sign * (car->speed_integral - previous_i) > 0.0f)
                {
                    car->speed_integral = previous_i;
                }
            }
        }
        car->target_deg = requested;
        if (car->target_diff_rps != 0.0f)
        {
            /* 静止时差速 PI 单独只给每轮约 9‰。按速度误差补足起转力，
             * 实测轮差接近目标后退出，保留原差速限幅。 */
            const float ref = car->target_diff_rps;
            const float error = ref - (wheels.left_rps - wheels.right_rps);
            const float assist = error * ref > 0.0f
                ? limit_symmetric(error * 140.0f, 84.0f) : 0.0f;
            const float pi_turn = turn_loop(ref, wheels, &car->turn_integral);
            car->diff_pwm = limit_symmetric(pi_turn + assist, MAX_DIFFERENCE);
        }
        else if (car->mode == MODE_TURN)
        {
            car->diff_pwm = turn_loop(car->target_diff_rps, wheels, &car->turn_integral);
        }
    }

    /* 直立环始终按最快的控制周期运行。A 模式下，目标角和差分均保持 0；
     * B/C 模式下目标角由速度外环给定。 */
    Attitude pd_pose = *pose;
    pd_pose.rate_dps = damping_rate(car, pose->rate_dps);
    const float pd = angle_loop(car->target_deg, &pd_pose) + push_assist(car, pose);
    /* 直立积分单独限幅，饱和后只允许向回退。默认 Ki=0。 */
    const float err = pose->angle_deg - car->target_deg;
    const float next = limit_symmetric(car->angle_i + gains.v[A_KI]*err*CONTROL_DT, 50.0f);
    if (fabsf(pd+next)<=PWM_LIMIT || (pd+next)*err<0) { car->angle_i = next; }
    const float common = pd + car->angle_i + catch_start(car, pose, wheels);

    /* 横滚阻尼：两轮平衡车在横滚（左右）方向天然不稳定，仅靠俯仰环无法
     * 纠正。用横滚角速度产生差速，车往一侧横滚时两轮反向修正，抑制左右
     * 大幅摆动。转向环（C 模式）的差速与横滚阻尼叠加。 */
    const float roll_diff = ROLL_DAMP_GAIN * pose->roll_rate;
    return mix_wheels(common, car->diff_pwm + roll_diff);
}
