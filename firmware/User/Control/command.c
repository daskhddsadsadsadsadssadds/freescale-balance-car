/* 运动只改变控制目标。前后速度和转弯差速由闭环跟踪，不直接写 PWM。 */
#include "control.h"
#include "car_config.h"
#include <math.h>

static void end_tap(Controller *car)
{
    car->ease_ms = 0U;
    car->tap = 0;
    car->accel_sign[0] = car->accel_sign[1] = 0;
    car->confirm_shock = false;
    car->accel_hits = 0U;
    car->transient_ms = 0;
    car->tap_ms = 0;
    car->target_rps = 0;
    car->target_diff_rps = 0;
    car->diff_pwm = 0;
    car->turn_integral = 0;
    /* 保留速度环积分，避免丢失维持平衡所需的长期修正。 */
}

/* 起步和转向仍要求静稳。加速时加速度计也会感受到车轮带来的平移加速度。 */
static bool drive_allowed(Controller *car, const Attitude *pose)
{
    if (car->tap != 'W' && car->tap != 'S') { return control_ready(pose); }
    /* 行进中用三帧中值角判定加速度退出，消除起步追赶与振动的平移尖峰误杀。
     * 中值角在低倾角、低角速度时是三帧中值，真实倾倒时退回原始角，
     * 因此不会漏报真实失稳。融合角与角速度判定保持不变。 */
    const float accel = pose->accel_med_deg;
    if (!isfinite(pose->angle_deg) || !isfinite(pose->rate_dps) ||
        !isfinite(accel) || fabsf(pose->angle_deg) > START_ANGLE_DEG ||
        fabsf(pose->rate_dps) >= DRIVE_RATE_CUTOFF ||
        fabsf(accel) >= DRIVE_ACCEL_HARD)
    {
        return false;
    }
    /* 判断连续三帧的正负交替。只影响联合退出，姿态融合和倾倒保护使用原信号。 */
    const int sign = accel > START_ANGLE_DEG ? 1 :
                     accel < -START_ANGLE_DEG ? -1 : 0;
    const bool alternating = sign && car->accel_sign[0] == -sign &&
                             car->accel_sign[1] == sign;
    car->accel_sign[1] = car->accel_sign[0];
    car->accel_sign[0] = sign;

    const bool small = fabsf(pose->angle_deg) < DRIVE_HOLD_ANGLE;
    const bool slow = fabsf(pose->rate_dps) < START_RATE_DPS;
    if (car->confirm_shock)
    {
        /* 下一帧必须回到正常窗口，不允许连续推迟。 */
        if (sign || !small || !slow) { return false; }
        car->confirm_shock = false;
    }
    const bool hit = fabsf(accel) >= DRIVE_ACCEL_CUTOFF;
    if (hit && (car->accel_hits || !small)) { return false; }
    if (hit && fabsf(pose->rate_dps) >= DRIVE_HOLD_RATE)
    {
        if (!alternating || !slow) { return false; }
        car->confirm_shock = true;
    }
    car->accel_hits = ((car->accel_hits << 1) | (hit ? 1U : 0U)) & 3U;
    car->transient_ms = control_ready(pose) ? 0U : car->transient_ms + CONTROL_MS;
    return car->transient_ms < DRIVE_CONFIRM_MS;
}

/* 以 3 秒曲线作为上限。只约束遥控目标，反馈仍使用双轮真实平均速度。
 * 如果车轮滞后，先让车追上；若姿态波动，暂停提速。计时始终继续。 */
static float drive_reference(Controller *car, const Attitude *pose,
                             float sign, float envelope)
{
    const float measured = car->speed_valid ? sign * car->last_speed : 0.0f;
    const float follow = fmaxf(0.0f, measured) + DRIVE_LEAD_RPS;
    const float current = fabsf(car->target_rps);
    const float step = 1.5f * TAP_SPEED_RPS * CONTROL_MS / TAP_DRIVE_RAMP_MS;
    /* 波动当帧仍暂停加速。之后只减小提速步长，减速和取消不受影响。
     * 再次出现波动就重新计时，动作总时长不变。 */
    float rise = step;
    if (fabsf(pose->accel_med_deg) >= DRIVE_HOLD_ACCEL)
    {
        car->ease_ms = DRIVE_EASE_MS;
    }
    else if (car->ease_ms)
    {
        rise *= 0.5f;
        car->ease_ms -= CONTROL_MS;
    }
    float desired = fminf(envelope, follow);
    /* 刚起步时限制目标与实测轮速的差值。按同向轮速连续放开，
     * 避免车轮尚未起转，车身就被要求继续前倾。倒车使用同一条曲线。
     * 瞬间测速回落只暂停新增目标，减速仍由原来的曲线和跟随限制决定。 */
    const float forward = fmaxf(0.0f, measured);
    const float ratio = fminf(1.0f, forward / LEAD_FULL_RPS);
    const float lead = START_LEAD_RPS + ratio * (DRIVE_LEAD_RPS - START_LEAD_RPS);
    desired = fminf(desired, fmaxf(current, forward + lead));
    if (fabsf(pose->angle_deg) >= DRIVE_HOLD_ANGLE ||
        fabsf(pose->rate_dps) >= DRIVE_HOLD_RATE ||
        fabsf(pose->accel_med_deg) >= DRIVE_HOLD_ACCEL)
    {
        desired = fminf(desired, current);
    }
    /* 轮速瞬间抖动也不允许目标阶跃，末段按原定时间减速。 */
    const float next = fmaxf(current-step, fminf(desired, current+rise));
    return sign * fminf(envelope, next);
}

static void advance_tap(Controller *car, const Attitude *pose)
{
    if (!car->tap) { return; }
    const bool drive = car->tap == 'W' || car->tap == 'S';
    const unsigned duration = drive ? TAP_DRIVE_MS : TAP_TURN_MS;
    const unsigned ramp = drive ? TAP_DRIVE_RAMP_MS : TAP_TURN_RAMP_MS;
    if (car->tap_ms >= duration)
    {
        end_tap(car);
        return;
    }
    const unsigned left = duration - car->tap_ms;
    const float up = (float)(car->tap_ms + CONTROL_MS) / ramp;
    const float down = (float)left / ramp;
    const float scale = fminf(1.0f, fminf(up, down));
    const float sign = car->tap == 'W' || car->tap == 'R' ? 1.0f : -1.0f;
    if (drive)
    {
        /* 三次平滑曲线让起步和收尾的加速度从零过渡。
         * 中段最大斜率为平均值的 1.5 倍，仍受轮速反馈约束。 */
        const float smooth = scale * scale * (3.0f - 2.0f * scale);
        car->target_rps = drive_reference(car, pose, sign, TAP_SPEED_RPS * smooth);
    }
    else
    {
        /* 差速定义为左轮减右轮。左转时右轮相对更快。 */
        car->target_diff_rps = sign * TAP_DIFF_RPS * scale;
    }
    car->tap_ms += CONTROL_MS;
}

/* 主循环每 10 ms 调一次，无按键也必须推进动作计时。 */
void control_command(Controller *car, char command, const Attitude *pose)
{
    if (command == 'X')
    {
        *car = (Controller){0};
        return;
    }
    if (car->mode == MODE_IDLE && control_ready(pose))
    {
        if (command == 'A') { car->mode = MODE_ANGLE; }
        if (command == 'B') { car->mode = MODE_SPEED; }
        if (command == 'C') { car->mode = MODE_TURN; }
        return;
    }
    if (car->mode != MODE_SPEED && car->mode != MODE_TURN) { return; }
    if (command == '0' || !drive_allowed(car, pose))
    {
        end_tap(car);
        return;
    }
    /* 连点不续时、不排队。断连后也会在本次窗口末端归零。 */
    if (!car->tap && (command == 'W' || command == 'S' ||
                      command == 'L' || command == 'R'))
    {
        end_tap(car);
        car->tap = command;
    }
    advance_tap(car, pose);
}

