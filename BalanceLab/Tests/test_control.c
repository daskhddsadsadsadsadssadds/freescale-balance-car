#include "control.h"
#include "bench.h"
#include "sweep.h"
#include "ground.h"
#include "deadzone.h"
#include "loops.h"
#include "pid.h"
#include "car_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static void test_encoder(void)
{
    assert(encoder_delta(1U, 65534U) == 3);
    assert(encoder_delta(65534U, 1U) == -3);
    assert(encoder_delta(10U, 10U) == 0);
}

/* 用机械平衡点作为基准，构造任意相对角的理想静态样本。 */
static ImuSample sample_at(float relative_deg, int16_t gz)
{
    const float rad = (PITCH_TRIM_DEG + relative_deg) * 0.01745329252f;
    return (ImuSample){(int16_t)lroundf(16384.0f * cosf(rad)),
                       (int16_t)lroundf(-16384.0f * sinf(rad)), gz};
}

/* 校准只估算陀螺仪零偏，不能每次都把开机时的姿态当成机械平衡点。 */
static void test_pitch_trim(void)
{
    Attitude pose = {0};
    ImuSample still = sample_at(0.0f, 46);
    assert(attitude_calibrate(&pose, &still, 1U));
    assert(fabsf(pose.angle_deg) < 0.01f);
    for (unsigned i = 0; i < 200U; ++i)
    {
        assert(attitude_update(&pose, still));
    }
    assert(fabsf(pose.accel_deg) < 0.01f && fabsf(pose.angle_deg) < 0.01f);
    assert(fabsf(angle_loop(0.0f, &pose)) < 0.2f);
    for (int direction = -1; direction <= 1; direction += 2)
    {
        const float tilt = 3.0f * (float)direction;
        still = sample_at(tilt, 46);
        assert(attitude_calibrate(&pose, &still, 1U));
        assert(fabsf(pose.angle_deg - tilt) < 0.01f);
        assert(attitude_update(&pose, still));
        assert(fabsf(angle_loop(0.0f, &pose) - ANGLE_KP * tilt) < 0.2f);
        still = sample_at(8.5f * (float)direction, 46);
        assert(!attitude_calibrate(&pose, &still, 1U));
    }
}

static void test_filter(void)
{
    Attitude pose = {0};
    ImuSample samples[] = {{16384, 0, 16}, {16384, 0, 18}};
    assert(attitude_calibrate(&pose, samples, 2));
    assert(pose.bias_raw == 17.0f);
    assert(attitude_update(&pose, (ImuSample){16384, 0, 1327}));
    assert(fabsf(pose.rate_dps - 10.0f) < 0.001f);
    assert(fabsf(pose.angle_deg + PITCH_TRIM_DEG - 0.098f) < 0.001f);
    assert(!attitude_update(&pose, (ImuSample){0}));
    samples[1].ax = 0;
    assert(!attitude_calibrate(&pose, samples, 2));
}

static void test_angle(void)
{
    Controller car = {0};
    Attitude pose = {0};
    const WheelSpeed speed = {1.0f, 2.0f};
    assert(control_step(&car, &pose, speed, true).left == 0);
    control_command(&car, 'A', &pose);
    pose.angle_deg = 3.0f;
    MotorOutput pwm = control_step(&car, &pose, speed, true);
    assert(pwm.left == 60 && pwm.right == 60);
    pose.rate_dps = -10.0f;
    assert(control_step(&car, &pose, speed, false).left < pwm.left);
    pose.angle_deg = -25.0f;
    assert(control_step(&car, &pose, speed, false).left == -PWM_LIMIT);
    assert(car.target_deg == 0.0f);
}

static void test_cascade(void)
{
    Controller car = {0};
    const Attitude pose = {0};
    control_command(&car, 'B', &pose);
    control_command(&car, 'W', &pose);
    const WheelSpeed speed = {0};
    (void)control_step(&car, &pose, speed, false);
    assert(car.target_deg == 0.0f);
    (void)control_step(&car, &pose, speed, true);
    assert(car.target_deg > 0.0f && car.target_deg <= MAX_LEAN_DEG);
    control_command(&car, 'X', &pose);
    assert(car.target_deg == 0.0f && car.speed_integral == 0.0f);
    control_command(&car, 'C', &pose);
    control_command(&car, 'R', &pose);
    const MotorOutput pwm = control_step(&car, &pose, speed, true);
    assert(pwm.left > 0 && pwm.left == -pwm.right);
}

static void test_interlocks(void)
{
    Controller car = {0};
    Attitude pose = {.angle_deg = 15.0f};
    const WheelSpeed speed = {0};
    control_command(&car, 'A', &pose);
    assert(car.mode == MODE_IDLE);
    pose.angle_deg = 0.0f;
    control_command(&car, 'A', &pose);
    pose.angle_deg = STOP_ANGLE_DEG;
    assert(control_step(&car, &pose, speed, false).right == 0);
    pose.angle_deg = 0.0f;
    control_command(&car, 'B', &pose);
    assert(car.mode == MODE_FAULT);
    control_command(&car, 'X', &pose);
    control_command(&car, 'B', &pose);
    for (unsigned i = 0; i < LINK_TIMEOUT_MS / CONTROL_MS; ++i)
    {
        (void)control_step(&car, &pose, speed, true);
    }
    assert(car.mode == MODE_FAULT);
    control_command(&car, 'X', &pose);
    control_command(&car, 'A', &pose);
    for (unsigned i = 0; i < 500U; ++i)
    {
        if (i % 20U == 0U) { control_command(&car, 'H', &pose); }
        (void)control_step(&car, &pose, speed, false);
    }
    assert(car.mode == MODE_ANGLE);
    control_command(&car, 'X', &pose);
    assert(car.mode == MODE_IDLE);
}

/* 左右镜像方向先换成同一物理方向，再看平均速度。 */
static void test_wheel_speed(void)
{
    const WheelSpeed forward = wheel_speed_from_counts(-78, 78);
    assert(fabsf(forward.left_rps - 1.0f) < 0.0001f);
    assert(fabsf(forward.right_rps - 1.0f) < 0.0001f);
    const WheelSpeed pivot = wheel_speed_from_counts(39, 39);
    assert(fabsf(pivot.left_rps + 0.5f) < 0.0001f);
    assert(fabsf(pivot.right_rps - 0.5f) < 0.0001f);
}

/* 饱和时禁止继续积累同向误差，反向误差可以让积分退回。 */
static void test_pi_limit(void)
{
    float integral = 3.0f;
    const float saturated = pi_step(2.0f, 1.0f, 1.0f, 0.5f, 4.0f, &integral);
    assert(saturated == 4.0f && integral == 3.0f);
    const float recovery = pi_step(-1.0f, 1.0f, 1.0f, 0.5f, 4.0f, &integral);
    assert(recovery == 1.5f && integral == 2.5f);
}

/* 公共量相同，改变差分的符号就能交换快轮和慢轮。 */
static void test_mix(void)
{
    const MotorOutput right = mix_wheels(80.0f, 20.0f);
    const MotorOutput left = mix_wheels(80.0f, -20.0f);
    assert(right.left == 90 && right.right == 70);
    assert(left.left == 70 && left.right == 90);
    const MotorOutput clipped = mix_wheels(PWM_LIMIT - 10.0f, 40.0f);
    assert(clipped.left == PWM_LIMIT && clipped.right == PWM_LIMIT - 30);
}

/* '0' 保持闭环，'X' 回待机。普通乱码不能替代心跳。 */
static void test_commands(void)
{
    Controller car = {0};
    const Attitude pose = {0};
    control_command(&car, 'C', &pose);
    control_command(&car, 'W', &pose);
    control_command(&car, 'L', &pose);
    assert(car.target_rps > 0.0f && car.target_diff_rps < 0.0f);
    car.silence_ms = 80U;
    control_command(&car, '?', &pose);
    assert(car.silence_ms == 80U);
    control_command(&car, '0', &pose);
    assert(car.target_rps == 0.0f && car.target_diff_rps == 0.0f);
    assert(car.mode == MODE_TURN && car.silence_ms == 0U);
    control_command(&car, 'X', &pose);
    assert(car.mode == MODE_IDLE);
}

/* 验证单帧噪声不会导致误判，同时拒绝倾斜、晃动和转动。 */
static void test_static_calibration(void)
{
    ImuSample frames[150];
    Attitude pose = {0};
    for (unsigned i = 0; i < 150U; ++i)
    {
        frames[i] = sample_at(0.0f, 130);
    }
    frames[0] = sample_at(-2.8f, 130);  /* 第一帧偏约 2.8°，随后保持静止 */
    assert(attitude_calibrate(&pose, frames, 150U));
    assert(pose.bias_raw == 130.0f && fabsf(pose.angle_deg) < 0.1f);

    frames[0] = sample_at(0.0f, 130);
    frames[40].ax = 7601;
    assert(!attitude_calibrate(&pose, frames, 150U));
    frames[40] = sample_at(-10.0f, 130);
    assert(!attitude_calibrate(&pose, frames, 150U));
    frames[40] = sample_at(0.0f, 520);
    assert(!attitude_calibrate(&pose, frames, 150U));
    frames[40].gz = 130;

    /* 末段移动，整段方差虽小，窗口均值却移动了 2° 以上。 */
    for (unsigned i = 142; i < 150U; ++i)
    {
        frames[i] = sample_at(-2.5f, 130);
    }
    assert(!attitude_calibrate(&pose, frames, 150U));

    /* 来回抖动，窗口均值接近 0，但逐帧角度波动超过标准差上限。 */
    for (unsigned i = 0; i < 150U; ++i)
    {
        frames[i] = sample_at((i % 2U == 0U) ? 1.6f : -1.6f, 130);
    }
    assert(!attitude_calibrate(&pose, frames, 150U));
    assert(pose.bias_raw == 130.0f && fabsf(pose.angle_deg) < 0.1f);
}


/* 按实车六轴记录核对俯仰符号。先确认前后倾角，再验证 GZ 的角速度方向。 */
static void test_pitch_direction(void)
{
    Attitude pose = {0};
    assert(attitude_update(&pose, (ImuSample){13469, -9792, 0}));
    assert(fabsf(pose.accel_deg + PITCH_TRIM_DEG - 36.02f) < 0.1f);
    assert(attitude_update(&pose, (ImuSample){15528, 6032, 0}));
    assert(fabsf(pose.accel_deg + PITCH_TRIM_DEG + 21.23f) < 0.1f);

    pose = (Attitude){0};
    assert(attitude_update(&pose, sample_at(5.0f, 1310)));
    assert(pose.rate_dps > 0.0f && pose.angle_deg > 0.0f);
    assert(angle_loop(0.0f, &pose) > 0.0f);
    pose = (Attitude){0};
    assert(attitude_update(&pose, sample_at(-5.0f, -1310)));
    assert(pose.rate_dps < 0.0f && pose.angle_deg < 0.0f);
    assert(angle_loop(0.0f, &pose) < 0.0f);
}

/* 脱机架空测试：倒计时零输出、毫秒回绕、方向、限幅、超时和主动取消。 */
static void test_bench(void)
{
    Bench test = {0};
    Controller car = {0};
    Attitude pose = {0};
    WheelSpeed wheels = {0};
    const uint32_t start = UINT32_MAX - 1000U;
    bench_begin(&test, start);
    MotorOutput out = bench_step(&test, &car, &pose, wheels, start + 2999U, true, 0);
    assert(test.stage == BENCH_WAIT && car.mode == MODE_IDLE && out.left == 0);
    out = bench_step(&test, &car, &pose, wheels, start + 3000U, true, 0);
    assert(test.stage == BENCH_RUN && car.mode == MODE_ANGLE && out.right == 0);
    for (unsigned t = 3010U; t < 13000U; t += 10U)
    {
        pose.angle_deg = t < 8000U ? 10.0f : -10.0f;
        out = bench_step(&test, &car, &pose, wheels, start + t, true, 0);
        assert(out.left == (t < 8000U ? 180 : -180) && out.left == out.right);
    }
    out = bench_step(&test, &car, &pose, wheels, start + 13000U, true, 0);
    assert(test.stage == BENCH_DONE && car.mode == MODE_IDLE && !out.left && !out.right);

    for (int cause = 0; cause < 7; ++cause)
    {
        bench_begin(&test, 0U);
        pose = (Attitude){0};
        wheels = (WheelSpeed){0};
        if (cause < 4)
        {
            (void)bench_step(&test, &car, &pose, wheels, 3000U, true, 0);
        }
        if (cause == 0) { pose.angle_deg = -12.0f; }
        if (cause == 1) { pose.rate_dps = 70.0f; }
        if (cause == 4) { pose.accel_deg = 4.1f; }
        if (cause == 5) { wheels.left_rps = 0.2f; }
        if (cause == 6) { pose.accel_deg = NAN; }
        out = bench_step(&test, &car, &pose, wheels, 3200U, cause != 2, cause == 3 ? 'X' : 0);
        assert(test.stage == BENCH_STOP && car.mode == MODE_IDLE && !out.left && !out.right);
    }
}

/* 检查每档起转前都经过静止窗口，通信中断或误操作都会回到零输出。 */
static void test_sweep(void)
{
    const Attitude pose = {0};
    const WheelSpeed still = {0};
    Sweep s;
    const uint32_t origin = UINT32_MAX - 600U;
    sweep_begin(&s, origin);
    MotorOutput out = {0};
    unsigned on = 0U;
    for (unsigned t = 0U; t <= 12000U; t += CONTROL_MS)
    {
        const float rps = (float)out.left / 250.0f;
        const WheelSpeed v = {rps, rps};
        out = sweep_update(&s, &pose, v, t % 50U == 0U, origin + t, true,
                           t % 250U == 0U ? 'H' : 0);
        assert(out.left == out.right && out.left >= -120 && out.left <= 120);
        if (out.left != 0)
        {
            assert(++on <= 35U);
        }
        else
        {
            on = 0U;
        }
    }
    assert(s.result == SWEEP_DONE && s.step == 16U && out.left == 0);
    for (int i = 0; i < 16; ++i)
    {
        const int duty = (i < 8 ? 1 : -1) * (50 + 10 * (i % 8));
        assert(s.rows[i].pwm == duty && s.rows[i].count >= 3U);
        assert(s.rows[i].left[0] * duty > 0 && s.rows[i].right[2] * duty > 0);
    }

    static const uint32_t reasons[] = {
        SWEEP_PITCH, SWEEP_LIMIT, SWEEP_REVERSE, SWEEP_RIGHT, SWEEP_ACCEL,
        SWEEP_TIMEOUT, SWEEP_CANCEL, SWEEP_CANCEL, SWEEP_CANCEL, SWEEP_RATE, SWEEP_LEFT
    };
    for (unsigned fault = 0; fault < sizeof(reasons) / sizeof(reasons[0]); ++fault)
    {
        sweep_begin(&s, 0U);
        for (unsigned t = 0U; t <= 350U; t += 50U)
        {
            out = sweep_update(&s, &pose, still, true, t, true, 0);
        }
        assert(out.left == 50);
        Attitude bad = pose;
        WheelSpeed v = still;
        if (fault == 0) { bad.angle_deg = 10.0f; }
        if (fault == 1) { bad.rate_dps = NAN; }
        if (fault == 2) { v.left_rps = -0.5f; }
        if (fault == 3) { v.right_rps = 1.5f; }
        if (fault == 4) { bad.accel_deg = -16.0f; }
        if (fault == 9) { bad.rate_dps = -45.0f; }
        if (fault == 10) { v.left_rps = -1.3f; }
        const unsigned now = fault == 5 ? 1000U : 500U;
        out = sweep_update(&s, &bad, v, true, now, fault != 6,
                           fault == 7 ? 'X' : fault == 8 ? 'A' : 0);
        assert(s.result == reasons[fault] && out.left == 0 && out.right == 0);
        assert(sweep_update(&s, &pose, still, true, now + 10U, true, 'H').left == 0);
    }
    sweep_begin(&s, 0U);
    out = sweep_update(&s, &pose, (WheelSpeed){0.2f, 0.0f}, true, 900U, true, 0);
    assert(s.result == SWEEP_MOVING && !out.left && !out.right);
}

/* 逐点验证所有 int16_t 输入。小信号不放大，换向无残留，高端限幅不变。 */
static void test_deadzone(void)
{
    int previous = -PWM_LIMIT;
    for (int32_t input = INT16_MIN; input <= INT16_MAX; ++input)
    {
        const int output = deadzone_apply((int16_t)input);
        assert(output >= -PWM_LIMIT && output <= PWM_LIMIT);
        assert(output >= previous && output - previous <= 2);
        assert(input == 0 ? output == 0 : (output > 0) == (input > 0));
        if (input >= 0 && input <= PWM_LIMIT)
        {
            assert(output == -deadzone_apply((int16_t)-input));
            assert(output >= input && output - input <= DZ_BOOST);
            if (input <= DZ_START || input >= DZ_END) { assert(output == input); }
        }
        previous = output;
    }
    assert(deadzone_apply(50) == 70 && deadzone_apply(0) == 0);
    assert(deadzone_apply(-50) == -70 && deadzone_apply(0) == 0);
}

/* 两种实验共用原有的停稳、超时及保护条件。普通扫档已有独立测试。 */
static void test_comparison(void)
{
    const int expected[] = {30, 35, 40, 55, 50, 70, 60, 79};
    const Attitude pose = {0};
    const WheelSpeed still = {0};
    Sweep s;
    sweep_begin(&s, 0U);
    s.profile = SWEEP_RAW_COMP;
    for (unsigned t = 0U; t <= 12000U; t += CONTROL_MS)
    {
        MotorOutput out = sweep_update(&s, &pose, still, t % 50U == 0U, t, true,
                                       t % 250U == 0U ? 'H' : 0);
        assert(out.left == out.right && out.left >= -80 && out.left <= 80);
    }
    assert(s.result == SWEEP_DONE && s.step == SWEEP_STEPS);
    for (unsigned i = 0; i < SWEEP_STEPS; ++i)
    {
        assert(s.rows[i].pwm == (i < 8U ? 1 : -1) * expected[i % 8U]);
        assert(s.rows[i].count >= 3U);
    }
    sweep_begin(&s, 0U);
    assert(s.profile == SWEEP_NORMAL);
    s.profile = SWEEP_RAW_COMP;
    for (unsigned t = 0; t <= 1100U; t += CONTROL_MS)
    {
        (void)sweep_update(&s, &pose, still, t % 50U == 0U, t, true, 'H');
    }
    assert(s.driving && s.step == 1U);
    assert(!sweep_update(&s, &pose, still, false, 1110U, true, 'X').left);
    assert(s.result == SWEEP_CANCEL && !s.driving);
}

/* 左右轮、正反向都要保持单调性。混合指令时不能把一轮的方向套给另一轮。 */
static void test_independent_boost(void)
{
    int previous = -PWM_LIMIT;
    for (int32_t i = INT16_MIN; i <= INT16_MAX; ++i)
    {
        const int16_t raw = (int16_t)i;
        const MotorOutput out = deadzone_wheels((MotorOutput){raw, raw});
        assert(out.left >= previous && out.left - previous <= 3);
        assert(out.left >= -PWM_LIMIT && out.left <= PWM_LIMIT);
        assert(out.right == deadzone_apply(raw));
        if (i >= -DZ_START && i <= DZ_START) { assert(out.left == raw); }
        if (i >= DZ_END || i <= -DZ_END) { assert(out.left == out.right); }
        if (i != 0) { assert((out.left > 0) == (i > 0)); }
        previous = out.left;
    }
    const MotorOutput pair = deadzone_wheels((MotorOutput){-50, 50});
    assert(pair.left == -75 && pair.right == 70);
}

static void test_pair(void)
{
    const Attitude pose = {0};
    const WheelSpeed rest = {0};
    const int target[] = {70,72,72,70,70,72,72,70,-70,-75,-75,-70,-70,-75,-75,-70};
    Sweep s;
    sweep_begin(&s, 0U);
    s.profile = SWEEP_PAIR;
    unsigned pulses[16] = {0};
    for (unsigned t = 0; t <= 12000U; t += CONTROL_MS)
    {
        MotorOutput out = sweep_update(&s, &pose, rest, t % 50U == 0U, t, true,
                                       t % 250U == 0U ? 'H' : 0);
        if (s.driving)
        {
            assert(s.step < SWEEP_STEPS && out.left == target[s.step]);
            assert(out.right == (s.step < 8U ? 70 : -70));
            ++pulses[s.step];
        }
        else { assert(!out.left && !out.right); }
    }
    assert(s.result == SWEEP_DONE && s.step == SWEEP_STEPS);
    for (unsigned i = 0; i < SWEEP_STEPS; ++i)
    {
        assert(pulses[i] == 35U && s.rows[i].pwm == target[i]);
        assert(s.rows[i].right_pwm == (i < 8U ? 70 : -70));
    }
}

/* 真实姿态输入的短测，覆盖延时、方向、限幅、断联和时长。 */
/* 穷举测速与控制的相位差，并模拟等待过程中缺帧、姿态变化及取消。 */
static void test_air_entry(void)
{
    for (unsigned n = 0; n < 11U; ++n)
    {
        Sweep s;
        const uint32_t base = UINT32_MAX - 45U;
        sweep_begin(&s, base);
        s.profile = SWEEP_RESPONSE;
        Attitude p = {.angle_deg = 1.0f};
        WheelSpeed v = {0};
        for (unsigned t = 0; t <= 100U; t += CONTROL_MS)
        {
            const bool fresh = n < 6U ? (t == n * 10U || t == n * 10U + 50U) : t == 0U;
            if (n == 7U && t == 30U) { p.angle_deg = 1.6f; }
            if (n == 8U && t == 30U) { p.rate_dps = 6.1f; }
            if (n == 9U && t == 30U) { v.left_rps = 0.06f; }
            const char cmd = n == 10U && t == 30U ? 'X' : 0;
            MotorOutput out = sweep_update(&s, &p, v, fresh, base + t, true, cmd);
            if (n < 6U && t == n * 10U + 50U)
            {
                assert(s.driving && out.left > 0 && out.right > 0);
                break;
            }
            assert(!s.driving && !out.left && !out.right);
        }
        if (n < 6U) { assert(s.driving); }
        else if (n == 6U) { assert(s.result == SWEEP_NO_SPEED); }
        else { assert(s.result == (uint32_t)(n == 10U ? SWEEP_CANCEL : SWEEP_LIMIT)); }
    }
}

static void test_response(void)
{
    Sweep s;
    Attitude pose = {0};
    const WheelSpeed rest = {0};
    for (unsigned attempt = 0; attempt < 6U; ++attempt)
    {
        sweep_begin(&s, 0U);
        s.profile = SWEEP_RESPONSE;
        pose = (Attitude){0};
        for (unsigned t = 0; t <= 500U; t += CONTROL_MS)
        {
            MotorOutput out = sweep_update(&s, &pose, rest, t % 50U == 0U, t, true, 'H');
            assert(!out.left && !out.right);
        }
        assert(s.driving);
        pose.angle_deg = 2.5f;
        MotorOutput out = sweep_update(&s, &pose, rest, true, 510U, true, 'H');
        assert(out.left == 72 && out.right == 70);
        pose.angle_deg = -2.5f;
        out = sweep_update(&s, &pose, rest, true, 520U, true, 'H');
        assert(out.left == -75 && out.right == -70);
        pose.angle_deg = 5.0f;
        out = sweep_update(&s, &pose, rest, true, 530U, true, 'H');
        assert(out.left == 80 && out.right == 80);
        if (attempt == 0U) { pose.angle_deg = -6.0f; }
        if (attempt == 1U) { pose.rate_dps = 35.0f; }
        if (attempt == 5U)
        {
            for (unsigned t = 540U; t < 9050U; t += CONTROL_MS)
            {
                const WheelSpeed following = {0.3f, 0.3f};
                (void)sweep_update(&s, &pose, following, t % 50U == 0U, t, true, 'H');
            }
        }
        out = sweep_update(&s, &pose, rest, true,
                           attempt == 5U ? 9050U : attempt == 2U ? 1530U : 540U,
                           attempt != 3U, attempt == 4U ? 'X' : 0);
        const SweepResult why[] = {SWEEP_PITCH, SWEEP_RATE, SWEEP_TIMEOUT,
                                   SWEEP_CANCEL, SWEEP_CANCEL, SWEEP_DONE};
        assert(!out.left && !out.right && s.result == (uint32_t)why[attempt]);
    }
}

static void test_onset(void)
{
    Sweep s;
    const Attitude pose = {0};
    const WheelSpeed still = {0};
    sweep_begin(&s, 0U);
    s.profile = SWEEP_ONSET;
    unsigned ticks = 0U;
    for (unsigned t = 0; t <= 8000U && s.result == SWEEP_ACTIVE; t += 10U)
    {
        MotorOutput out = sweep_update(&s, &pose, still, t % 50U == 0U, t, true, 'H');
        assert(out.left == out.right && out.left >= 0 && out.left <= 80);
        if (s.driving)
        {
            const bool ramp = s.step % 4U == 1U || s.step % 4U == 2U;
            const unsigned age = t - s.changed;
            assert(age < 600U && s.changed % 50U == 0U);
            assert(out.left == (int)(ramp && age < 300U ? age * 80U / 300U : 80U));
            ++ticks;
        }
        else { assert(out.left == 0); }
    }
    assert(ticks == 480U && s.step == 8U && s.result == SWEEP_DONE);
    for (unsigned i = 0; i < 3U; ++i)
    {
        sweep_begin(&s, 0U);
        s.profile = SWEEP_ONSET;
        for (unsigned t = 0; t <= 350U; t += 50U)
        {
            (void)sweep_update(&s, &pose, still, true, t, true, 0);
        }
        assert(s.driving);
        const WheelSpeed v = {i == 0U ? -0.15f : 0.0f, 0.0f};
        MotorOutput out = sweep_update(&s, &pose, v, true, i == 1U ? 1000U : 400U,
                                       true, i == 2U ? 'X' : 0);
        const SweepResult why[] = {SWEEP_REVERSE, SWEEP_TIMEOUT, SWEEP_CANCEL};
        assert(s.result == (uint32_t)why[i] && !out.left && !out.right);
    }
}

static void test_kick(void)
{
    const WheelSpeed still = {0};
    const Attitude pose = {0};
    for (int raw = -80; raw < 50; ++raw)
    {
        assert(kick_trial_pwm((int16_t)raw, still, 200U) == raw);
    }
    assert(kick_trial_pwm(53, still, 199U) == 53);
    assert(kick_trial_pwm(53, still, 200U) == 80);
    assert(kick_trial_pwm(66, still, 250U) == 66);
    assert(kick_trial_pwm(55, (WheelSpeed){0.04f, 0}, 210U) == 55);
    assert(kick_trial_pwm(55, (WheelSpeed){0, -0.04f}, 210U) == 55);
    Sweep s;
    sweep_begin(&s, 0U);
    s.profile = SWEEP_KICK;
    unsigned boosts = 0U;
    for (unsigned t = 0; t <= 8000U && s.result == SWEEP_ACTIVE; t += 10U)
    {
        MotorOutput out = sweep_update(&s, &pose, still, t % 50U == 0U, t, true, 'H');
        assert(out.left == out.right && out.left >= 0 && out.left <= 80);
        if (!s.driving) { assert(!out.left); continue; }
        const unsigned age = t - s.changed;
        const bool group = s.step == 1U || s.step == 2U || s.step == 5U || s.step == 6U;
        const bool boost = group && age >= 200U && age < 250U;
        const int expected = boost || age >= 300U ? 80 : (int)(age * 80U / 300U);
        assert(out.left == expected);
        if (boost) { ++boosts; }
    }
    assert(boosts == 20U && s.result == SWEEP_DONE && s.step == 8U);
    sweep_begin(&s, 0U);
    s.profile = SWEEP_KICK;
    s.driving = true;
    s.step = 1U;
    assert(sweep_update(&s, &pose, still, true, 200U, true, 0).left == 80);
    MotorOutput out = sweep_update(&s, &pose, still, false, 210U, true, 'X');
    assert(!out.left && !out.right && s.result == SWEEP_CANCEL);
}

/* 两个独立状态同步运行，每个控制周期检查方向镜像与限幅。 */
static void test_reverse_kick(void)
{
    Sweep f, r;
    const Attitude pose = {0};
    const WheelSpeed still = {0};
    sweep_begin(&f, 0U);
    sweep_begin(&r, 0U);
    f.profile = SWEEP_KICK;
    r.profile = SWEEP_KICK_REV;
    for (unsigned t = 0; t <= 8000U && r.result == SWEEP_ACTIVE; t += 10U)
    {
        MotorOutput a = sweep_update(&f, &pose, still, t % 50U == 0U, t, true, 'H');
        MotorOutput b = sweep_update(&r, &pose, still, t % 50U == 0U, t, true, 'H');
        assert(a.left == -b.left && a.right == -b.right && b.left >= -80 && b.left <= 0);
    }
    assert(r.step == 8U && r.result == SWEEP_DONE);
    for (unsigned i = 0; i < 3U; ++i)
    {
        sweep_begin(&r, 0U);
        r.profile = SWEEP_KICK_REV;
        r.driving = true;
        r.step = 1U;
        assert(sweep_update(&r, &pose, still, true, 200U, true, 0).left == -80);
        const WheelSpeed v = {i == 0U ? 0.2f : -0.2f, -0.2f};
        MotorOutput b = sweep_update(&r, &pose, v, true, i == 1U ? 1000U : 250U,
                                     true, i == 2U ? 'X' : 0);
        const SweepResult why[] = {SWEEP_REVERSE, SWEEP_TIMEOUT, SWEEP_CANCEL};
        assert(!b.left && !b.right && r.result == (uint32_t)why[i]);
    }
}

/* 交替起转。轮子仍在滑行时禁止切换，超过等待时间后取消整次实验。 */
static void test_alternate(void)
{
    Sweep s;
    const Attitude pose = {0};
    const WheelSpeed still = {0};
    sweep_begin(&s, 0U);
    s.profile = SWEEP_ALTERNATE;
    unsigned active = 0U;
    unsigned last_stop = 0U;
    for (unsigned t = 0; t <= 8500U && s.result == SWEEP_ACTIVE; t += 10U)
    {
        const bool was_driving = s.driving;
        const MotorOutput out = sweep_update(&s, &pose, still, t % 50U == 0U, t, true, 'H');
        if (s.driving)
        {
            if (!was_driving) { assert(t - last_stop >= 350U); }
            const unsigned age = t - s.changed;
            const int sign = s.step % 2U ? -1 : 1;
            assert(out.left == out.right && out.left * sign >= 0 && out.left * sign <= 80);
            if (age >= 200U && age < 250U) { assert(out.left == sign * 80); }
            if (age >= 300U) { assert(out.left == sign * 80); }
            ++active;
        }
        else
        {
            if (was_driving) { last_stop = t; }
            assert(!out.left && !out.right);
        }
    }
    assert(s.result == SWEEP_DONE && s.step == 8U && active == 480U);
    sweep_begin(&s, 0U);
    s.profile = SWEEP_ALTERNATE;
    s.step = 1U;
    for (unsigned t = 0; t <= 900U; t += 50U)
    {
        const WheelSpeed rolling = {0.15f, 0.0f};
        MotorOutput out = sweep_update(&s, &pose, rolling, true, t, true, 'H');
        assert(!out.left && !out.right && !s.driving);
    }
    assert(s.result == SWEEP_MOVING);
}

static void test_independent_kick(void)
{
    /* 上次第 2 档在 200 ms 的实测值。右轮已反转，左轮还没起转。 */
    const WheelSpeed recorded = {-0.012f, -0.102f};
    for (int dir = -1; dir <= 1; dir += 2)
    {
        for (int duty = 0; duty <= 80; ++duty)
        {
            const int16_t raw = (int16_t)(dir * duty);
            for (unsigned t = 190U; t <= 260U; t += 10U)
            {
                const bool assist = t >= 200U && t < 250U && duty >= 50;
                const int limit = duty < 60 ? duty + 20 : 80;
                const int expected = assist ? dir * limit : raw;
                const MotorOutput a = kick_independent(raw, recorded, t);
                const MotorOutput b = kick_independent(raw, (WheelSpeed){0.1f, 0}, t);
                const MotorOutput c = kick_independent(raw, (WheelSpeed){0}, t);
                const MotorOutput d = kick_independent(raw, (WheelSpeed){0.1f, 0.2f}, t);
                assert(a.left == expected && a.right == raw);
                assert(b.right == expected && b.left == raw);
                assert(c.left == (assist ? dir * 80 : raw) && c.left == c.right);
                assert(d.left == raw && d.right == raw);
            }
        }
    }
    Sweep s;
    const Attitude pose = {0};
    sweep_begin(&s, 0U);
    s.profile = SWEEP_INDEPENDENT;
    s.step = 1U;
    s.driving = true;
    MotorOutput out = sweep_update(&s, &pose, recorded, true, 200U, true, 0);
    assert(out.left == -73 && out.right == -53);
    out = sweep_update(&s, &pose, recorded, false, 240U, true, 0);
    assert(out.left == -80 && out.right == -64);
    out = sweep_update(&s, &pose, recorded, false, 250U, true, 0);
    assert(out.left == -66 && out.right == -66);
    out = sweep_update(&s, &pose, recorded, false, 260U, true, 'X');
    assert(!out.left && !out.right && s.result == SWEEP_CANCEL);
}

static void test_tracking(void)
{
    for (int side = 0; side < 3; ++side)
    {
        Sweep s;
        sweep_begin(&s, 0U);
        s.profile = SWEEP_RESPONSE;
        Attitude pose = {0};
        const WheelSpeed still = {0};
        (void)sweep_update(&s, &pose, still, true, 0U, true, 'H');
        (void)sweep_update(&s, &pose, still, true, 50U, true, 'H');
        const WheelSpeed rolling = {side == 1 ? -0.2f : 0.0f, side == 0 ? -0.2f : 0.0f};
        for (unsigned t = 510U; t <= 1300U; t += 10U)
        {
            pose.angle_deg = t < 760U ? 3.5f : -3.5f;
            const WheelSpeed v = t == 1000U ? (WheelSpeed){-0.2f, -0.2f} : rolling;
            MotorOutput out = sweep_update(&s, &pose, v, t % 50U == 0U, t, true, 'H');
            if (t < 1300U) { assert(s.result == SWEEP_ACTIVE && out.left && out.right); }
            else { assert(!out.left && !out.right); }
        }
        const SweepResult reasons[] = {SWEEP_LEFT_LAG, SWEEP_RIGHT_LAG, SWEEP_BOTH_LAG};
        assert(s.result == (uint32_t)reasons[side]);
    }
}

/* 防倒架模式逐周期测试。每个用例都从零输出开始，结束后不能自行重启。 */
#ifdef GROUND_DZ
static void test_ground_compensation(void)
{
    assert(ground_compensate(INT16_MIN) == -80);
    for (int i = 0; i <= PWM_LIMIT; ++i)
    {
        const int out = ground_compensate((int16_t)i);
        assert(out >= 0 && out <= 80 && ground_compensate((int16_t)-i) == -out);
        if (i <= 6) { assert(out == i); }
        if (i > 0) { assert(out >= ground_compensate((int16_t)(i - 1))); }
    }
    assert(ground_compensate(-18) == -70 && ground_compensate(-19) == -70);
}
#endif

#ifdef GROUND_DZ
/* 复现第一次前倾记录中接管后 120 ms 的回正动作，并测试镜像方向。 */
static void test_ground_damping(void)
{
    const WheelSpeed still = {0};
    for (int sign = -1; sign <= 1; sign += 2)
    {
        Sweep s;
        sweep_begin(&s, 0U);
        s.profile = SWEEP_GROUND;
        Attitude p = {0};
        for (unsigned t = 0U; t <= GROUND_WAIT_MS; t += CONTROL_MS)
        {
            (void)sweep_update(&s, &p, still, t % 50U == 0U, t, true, 'H');
        }
        assert(s.driving);
        p.angle_deg = sign * 0.8278f;
        p.rate_dps = sign * -19.0945f;
        MotorOutput out = sweep_update(&s, &p, still, false, GROUND_WAIT_MS + CONTROL_MS, true, 0);
#ifdef GROUND_KD1
        assert(out.left == sign && out.right == sign);
#else
        assert(out.left == -11 * sign && out.right == -11 * sign);
#endif
        /* 常规直立环仍按默认角速度增益计算。 */
        p = (Attitude){.rate_dps = 2.0f};
        assert(angle_loop(0.0f, &p) == 3.0f);
    }
}
#endif

#ifdef GROUND_FEEDBACK
static void test_ground_feedback(void)
{
    for (int sign = -1; sign <= 1; sign += 2)
    {
        const int16_t ref = (int16_t)(70 * sign);
        const MotorOutput base = {ref, ref};
        Sweep s = {0};
        s.tracking.previous = base;
        s.tracking.direction = sign;
        s.tracking.left = 2U;
        s.tracking.right = 1U;
        WheelSpeed v = {0};
        for (int i = 1; i <= 7; ++i)
        {
            const MotorOutput out = ground_feedback(&s, base, v);
            assert(out.left * sign == 70 + (i < 5 ? i : 5) && out.right == ref);
            s.tracking.previous = out;
        }
        v.left_rps = 0.05f * sign;
        assert(ground_feedback(&s, base, v).left == ref);
        v.left_rps = 0.0f;
        assert(!ground_feedback(&s, (MotorOutput){0}, v).left);
        assert(ground_feedback(&s, (MotorOutput){-ref,-ref}, v).left == -ref);
        s.tracking.left = 0U;
        s.tracking.right = 2U;
        assert(ground_feedback(&s, base, v).right == 71 * sign);
        assert(s.tracking.right == 2U);
    }
    /* 两种方向的实际控制路径。一路跟转、一路静止，第六帧必须停机。 */
    for (int side = 0; side < 2; ++side)
    {
        Sweep s;
        sweep_begin(&s, 0U);
        s.profile = SWEEP_GROUND;
        const float sign = side ? -1.0f : 1.0f;
        Attitude p = {.angle_deg = sign, .accel_deg = sign};
        for (unsigned t = 0; t <= 1300U; t += 10U)
        {
            const float moving = t > 1000U ? 0.08f * sign : 0.0f;
            WheelSpeed v = {side ? moving : 0.0f, side ? 0.0f : moving};
            MotorOutput out = sweep_update(&s, &p, v, t % 50U == 0U, t, true, 'H');
            if (t == 1100U)
            {
                assert((side ? out.right : out.left) * sign == 72);
                assert((side ? out.left : out.right) * sign == 71);
            }
            if (t < 1300U) { assert(s.result == SWEEP_ACTIVE); }
            else
            {
                assert(!out.left && !out.right && !s.driving);
                assert(s.result == (uint32_t)(side ? SWEEP_RIGHT_LAG : SWEEP_LEFT_LAG));
            }
        }
    }
}
#endif

static void test_ground(void)
{
    assert(sweep_signal(0, GROUND_PD_KEY, true) == 0);
    assert(sweep_signal(0, GROUND_PD_KEY, false) == 'X');
    assert(sweep_signal(0, 0x53575032U, false) == 'H');
    assert(sweep_signal('X', 0x53575032U, false) == 'X');
    assert(sweep_signal('H', 0U, false) == 'X');
    assert(sweep_signal(0, 0x53575033U, false) == 'X');
    const SweepResult expected[] = {
        SWEEP_DONE, SWEEP_MOVING, SWEEP_LIMIT, SWEEP_TIMEOUT, SWEEP_NO_SPEED,
        SWEEP_PITCH, SWEEP_ACCEL, SWEEP_RATE, SWEEP_LEFT, SWEEP_RIGHT,
        SWEEP_SKEW, SWEEP_TRAVEL, SWEEP_CANCEL, SWEEP_CANCEL, SWEEP_BOTH_LAG,
        SWEEP_LIMIT, SWEEP_TIMEOUT, SWEEP_DONE
    };
    for (unsigned n = 0; n < sizeof(expected) / sizeof(expected[0]); ++n)
    {
        Sweep s;
        const uint32_t base = n == 17U ? UINT32_MAX - 800U : 0U;
        sweep_begin(&s, base);
        s.profile = SWEEP_GROUND;
        unsigned driven = 0U;
        unsigned t = 0U;
        for (; t <= GROUND_WAIT_MS + 1100U; t += 10U)
        {
            Attitude p = {.angle_deg = 1.0f, .accel_deg = 1.0f};
            WheelSpeed v = {0};
            bool fresh = t % 50U == 0U;
            bool screen = true;
            const uint32_t request = t == 0U ? GROUND_PD_KEY : (t % 200U == 0U ? 0x53575032U : 0U);
            char cmd = sweep_signal(0, request, t == 0U);
            if (n == 1U && t == 0U) { v.right_rps = 0.04f; }
            if (n == 2U && t == 0U) { p.angle_deg = 1.51f; }
            if (n == 3U) { cmd = 0; }
            if (n == 4U && t > 0U) { fresh = false; }
            if (n == 16U && t > 200U) { cmd = 0; }
            if (t > GROUND_WAIT_MS)
            {
#ifdef GROUND_DZ
                /* 正常响应场景给出跟转反馈。第 14 组仍保持零速，验证堵转停机。 */
                if (n == 0U) { v = (WheelSpeed){0.08f, 0.08f}; }
                if (n == 17U) { v = (WheelSpeed){-0.08f, -0.08f}; }
#endif
                if (n == 5U) { p.angle_deg = -5.0f; }
                if (n == 6U) { p.accel_deg = 9.0f; }
                if (n == 7U) { p.rate_dps = 30.0f; }
                if (n == 8U) { v.left_rps = -0.6f; }
                if (n == 9U) { v.right_rps = 0.6f; }
                if (n == 10U) { v.left_rps = 0.25f; }
                if (n == 11U) { v = (WheelSpeed){0.4f, 0.4f}; }
                if (n == 12U) { cmd = 'X'; }
                if (n == 13U) { screen = false; }
                if (n == 14U) { p.angle_deg = 4.8f; }
                if (n == 15U) { p.rate_dps = NAN; }
                if (n == 17U) { p.angle_deg = t < GROUND_WAIT_MS + 200U ? -4.8f : -2.5f; }
            }
            MotorOutput out = sweep_update(&s, &p, v, fresh, base + t, screen, cmd);
            assert(out.left == out.right && out.left >= -80 && out.left <= 80);
            if (s.result != SWEEP_ACTIVE)
            {
                assert(!out.left && !out.right && !s.driving);
                out = sweep_update(&s, &p, v, true, base + t + 10U, true, 'H');
                assert(!out.left && !out.right);
                break;
            }
#ifndef GROUND_FAST_ENTRY
            if (t < GROUND_WAIT_MS)
            {
                assert(!s.driving && !out.left && !out.right);
                continue;
            }
#endif
            {
                assert(s.driving);
#ifdef GROUND_DZ
                if (n == 0U) { assert(out.left == 71); }
                if (n == 17U && t > GROUND_WAIT_MS) { assert(out.left == (t < GROUND_WAIT_MS + 200U ? -80 : -77)); }
#elif defined(GROUND_KP25)
                if (n == 0U) { assert(out.left == 25); }
                if (n == 17U && t > GROUND_WAIT_MS) { assert(out.left == (t < GROUND_WAIT_MS + 200U ? -80 : -62)); }
#else
                if (n == 0U) { assert(out.left == 20); }
                if (n == 17U && t > GROUND_WAIT_MS) { assert(out.left == (t < GROUND_WAIT_MS + 200U ? -80 : -50)); }
#endif
                ++driven;
            }
        }
        assert(s.result == (uint32_t)expected[n]);
        if (expected[n] == SWEEP_DONE) { assert(t == GROUND_WAIT_MS + 1000U && driven == 100U); }
        if (n == 3U) { assert(t == 500U && driven == (GROUND_WAIT_MS ? 0U : 50U)); }
        if (n == 4U) { assert(t == 100U); }
        if (n == 16U) { assert(t == 700U); }
    }
}

/* 启动请求可能落在两个测速点之间。首帧前必须零输出，超时后不可迟发。 */
#ifdef GROUND_FAST_ENTRY
static void test_ground_entry(void)
{
    const WheelSpeed still = {0};
    for (unsigned phase = 0; phase < 5U; ++phase)
    {
        Sweep s;
        sweep_begin(&s, 0U);
        s.profile = SWEEP_GROUND;
        const Attitude p = {.angle_deg = -1.0f, .accel_deg = -1.0f};
        for (unsigned t = 0; t <= phase * 10U; t += 10U)
        {
            const bool fresh = t == phase * 10U;
            MotorOutput out = sweep_update(&s, &p, still, fresh, t, true, 0);
            assert(s.driving == fresh && out.left == out.right);
            assert(fresh ? out.left < 0 : out.left == 0);
        }
    }
    for (unsigned reason = 0; reason < 4U; ++reason)
    {
        Sweep s;
        sweep_begin(&s, 0U);
        s.profile = SWEEP_GROUND;
        Attitude p = {0};
        (void)sweep_update(&s, &p, still, false, 0U, true, 0);
        if (reason == 0U) { p.rate_dps = 5.0f; }
        if (reason == 1U) { p.angle_deg = 1.51f; }
        const unsigned when = reason == 2U ? 60U : 10U;
        MotorOutput out = sweep_update(&s, &p, still, false, when, true, reason == 3U ? 'X' : 0);
        assert(!out.left && !out.right && s.result != SWEEP_ACTIVE);
        p = (Attitude){.angle_deg = 1.0f};
        out = sweep_update(&s, &p, still, true, when + 10U, true, 'H');
        assert(!out.left && !out.right && !s.driving);
    }
}

#endif
int main(void)
{
    test_encoder();
    test_filter();
    test_pitch_trim();
    test_pitch_direction();
    test_static_calibration();
    test_angle();
    test_cascade();
    test_interlocks();
    test_wheel_speed();
    test_pi_limit();
    test_mix();
    test_commands();
    test_bench();
    test_sweep();
    test_deadzone();
    test_comparison();
    test_independent_boost();
    test_pair();
    test_air_entry();
    test_response();
    test_onset();
    test_kick();
    test_reverse_kick();
    test_alternate();
    test_independent_kick();
    test_tracking();
#ifdef GROUND_DZ
    test_ground_compensation();
    test_ground_damping();
#endif
#ifdef GROUND_FEEDBACK
    test_ground_feedback();
#endif
    test_ground();
#ifdef GROUND_FAST_ENTRY
    test_ground_entry();
#endif
    puts("PASS: encoder, filter, pitch trim, pitch direction, static calibration, angle, cascade, interlocks, speed, PI limit, mix, commands, bench, sweep, deadzone, comparison, split, pair, response, onset, kick, reverse kick, alternate, independent kick, tracking, air entry, ground");
    return 0;
}
