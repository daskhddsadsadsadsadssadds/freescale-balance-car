/**
 * @file    app.c
 * @brief   整车任务入口。先读 app_init 和 app_poll，再跟进 run_control。
 *
 * 数据顺序：读取姿态 → 更新轮速 → 处理命令 → 计算控制量 → 写入电机。
 * 各步骤的实现分布在 Board 和 Control，本文件只负责组织调用。
 */
#include "app.h"
#include "drive_log.h"
#include "sweep.h"
#include "ground.h"
#include "bench.h"
#include "oled.h"
#include "reset_gate.h"
#include "car_config.h"
#include "console.h"
#include "tune.h"
#include "recal.h"
#include <stdio.h>
#include <math.h>
#include <string.h>
#include "control.h"
#include "deadzone.h"
#include "wheel_sync.h"
#include "yaw_hold.h"
#include "display.h"
#include "encoder.h"
#include "wheel_trace.h"
#include "imu.h"
#include "imu_trace.h"
#include "motor.h"
#include "scheduler.h"
#include "telemetry.h"
#include "stm32f1xx_hal.h"

/* 01 · 当前周期的数据。静态变量上电清零，因此默认模式为 MODE_IDLE。 */
#define SWEEP_START 0x53575031U
/* 续期请求由 sweep_signal 统一识别。 */
#define SWEEP_COMPARE 0x445A4331U  /* 单次补偿对比，不改变原起转实验 */
#define SWEEP_PAIR_KEY 0x445A5031U  /* 同一需求下比较统一与分轮补偿 */
#define SWEEP_PD_KEY   0x445A5431U  /* 限时架空响应，独立于常规控制 */
#define SWEEP_ONSET_KEY 0x4F4E5331U  /* 仅架空比较阶跃和斜坡起转 */
#define SWEEP_KICK_KEY 0x4B494331U   /* 架空斜坡短脉冲对照 */
#define SWEEP_REV_KEY 0x4B525631U    /* 独立反转请求，不改变正转实验 */
#define SWEEP_ALT_KEY 0x414C5431U    /* 从静止交替正反起转 */
#define SWEEP_IND_KEY 0x494E4431U    /* 分轮短脉冲，独立于原有交替实验 */

static volatile uint32_t sweep_request;
static Sweep sweep;
static Bench test;           /* 脱机短测的状态和计时，普通上电为 BENCH_OFF */

static WheelSync sync_state; /* 仅保留本测速周期的差速修正 */
static Controller car;       /* 工作模式、目标和两路积分 */
static Attitude pose;        /* 融合角、重力角、角速度 */
static WheelSpeed speed;     /* 最近一次有效轮速，两次采样之间保持 */
static MotorOutput output;   /* 本周期写入两轮的带符号指令 */
static const char *fault = "OK";
static bool halted;          /* 一旦置位，仅保留遥测，必须排除故障后复位 */
static bool cal_failed; /* 等待发送标定失败回执 */
static bool auto_balance;    /* 上电自主平衡：倾倒后扶正自动重新进入直立环 */

/* 02 · 硬件或调度异常。与可用 X 解除的倾倒、通信超时分开处理。 */
static void halt(const char *reason)
{
    motor_disable_pwm();
    reset_allow_menu(false);
    halted = true;
    fault = reason;
    drive_log_fault(reason, HAL_GetTick());
    car = (Controller){.mode = MODE_FAULT};
    output = (MotorOutput){0};
    display_fault(reason); /* 先关 PWM，随后才允许整屏写入。 */
}

/* 03 · 启动标定。先收集静止样本，再交给姿态模块判断是否合格。
 * 返回 0 表示成功，1 表示 IMU 读失败（硬件问题），2 表示姿态不合格（可重试）。 */
static int calibrate(void)
{
    /* 静态数组避免占用主栈，运行阶段不会重复申请内存。 */

    for (unsigned i = 0; i < CALIBRATION_SAMPLES; ++i)
    {
        if (!imu_read(&samples[i]))
        {
            return 1;
        }
        HAL_Delay(CALIBRATION_GAP_MS);
    }
    return attitude_calibrate(&pose, samples, CALIBRATION_SAMPLES) ? 0 : 2;
}

/* 04 · 启动顺序。任一步失败都保留对应的 err 字段，方便串口定位。 */
void app_init(void)
{
    tune_init();
    const BootChoice boot = reset_take();
    display_start();
    if (boot == BOOT_ASK && oled_ready())
    {
        /* PWM 和控制定时器尚未启动。确认页写完后才开放第二次 RESET。 */
        display_confirm();
        if (oled_ready())
        {
            reset_allow_confirm(true);
            HAL_Delay(8000U);
            reset_allow_confirm(false);
        }
        display_start();
    }
    if (boot == BOOT_TEST)
    {
        HAL_Delay(1000U); /* 松开复位键后先让车架稳定，再采集静止数据。 */
    }
    if (!imu_start())
    {
        halt("IMU_INIT");
        return;
    }
    /* 标定：IMU 读失败（1）才锁死；姿态不合格（2）只是车身没扶稳，
     * 原地重试直到竖直静止，避免反复按复位。 */
    for (;;)
    {
        const int cal = calibrate();
        if (cal == 1)
        {
            halt("CAL");
            return;
        }
        if (cal == 0)
        {
            break;
        }
        HAL_Delay(200U);
    }

    /* 电机从零占空比启动，编码器记录当前计数作为起点。 */
    if (!motor_start() || !encoder_start())
    {
        halt("WHEELS");
        return;
    }
    if (!console_start())
    {
        halt("UART");
        return;
    }

    if (boot == BOOT_TEST && oled_ready())
    {
        bench_begin(&test, HAL_GetTick());
    }
    /* 最后才开定时器，避免校准的阻塞延时触发控制超时。 */
    if (!scheduler_start())
    {
        halt("TIMER");
    }
    /* 上电自主平衡：标定和硬件就绪后，直接进入速度环平衡模式（MODE_SPEED）。
     * 速度外环把目标速度锁在 0，用轮速反馈抑制「持续前进」的漂移，让车
     * 停在原地，而不是纯直立环（MODE_ANGLE）那样以一个前倾角匀速前进。 */
    car = (Controller){.mode = MODE_SPEED};
    auto_balance = true;
}

/* 05 · 单次控制任务，默认每 10 ms 执行一次 ------------------------------- */
static void run_control(void)
{
    /* 第一步：读数失败就停机，不拿旧的车身角度继续控制。 */
    ImuSample sample;
    if (!imu_read(&sample))
    {
        halt("IMU_READ");
        return;
    }
    /* 总线读成功仍可能得到无效数据。单独提示，便于区分通信和姿态异常。 */
    /* 复用同一笔 IMU 读取，保留触发 IMU_DATA 的异常帧。读取失败时不填旧值。 */
    if (car.tap == 'W' || car.tap == 'S')
    {
        int16_t axes[6];
        imu_copy_axes(axes);
        drive_log_axes(axes);
    }
    if (!attitude_update_motion(&pose, sample, car.tap == 'W' || car.tap == 'S'))
    {
        halt("IMU_DATA");
        return;
    }

    /* 第二步：每 5 次才取一次轮速。没到采样时刻，外环不重复积分。 */
    const bool speed_ready = scheduler_speed_due();
    if (speed_ready)
    {
        speed = encoder_measure();
    }

    /* 第三步：本周期收到的停机命令在本周期生效。 */
    /* 每次任务最多解释一行。X 独立于串口发送状态，优先执行。 */
    static char reply[REPLY_SIZE];
    static bool stop_ack, stopped;
    static char drive_report[REPLY_SIZE]; /* 串口忙时保留最近的行进结果 */
    static float wheel_turns;
    char line[LINE_SIZE];
    char command = 0;
    bool answer = false;
    /* 每帧取走按键。待机、测试和标定期间收到的动作一律丢弃。 */
    const char key = console_motion();
    if (console_stop())
    {
        command = 'X';
        recal_cancel();
        cal_failed = false;
        stop_ack = true;
        stopped = true;
        auto_balance = false;
    }
    else if (cal_failed)
    {
        /* SAVE 回执可能仍在异步发送，不能提前覆盖发送缓冲区。 */
        while (console_read(line)) { }
        if (console_tx_ready())
        {
            snprintf(reply, sizeof(reply), "ERR CAL IDLE %s SEND SAVE TO RETRY\r\n", recal_error());
            answer = true;
            cal_failed = false;
        }
    }
    else if (recal_active())
    {
        /* 标定期间忽略普通命令，避免排队的 B 绕过失败保护。 */
        while (console_read(line)) { }
        const CalResult result = recal_step(&pose, sample, speed, HAL_GetTick());
        if (result == CAL_PASS || result == CAL_FAIL)
        {
            if (console_stop())
            {
                command = 'X';
                stop_ack = true;
            }
            else
            {
                if (result == CAL_PASS && console_tx_ready())
                {
                    car = (Controller){.mode = MODE_SPEED};
                    stopped = false;
                    auto_balance = true;
                    strcpy(reply,"OK CAL MODE 2 BALANCE\r\n");
                }
                else
                {
                    cal_failed = true;
                }
                answer = !cal_failed;
            }
        }
    }
    else if (key && !stop_ack)
    {
        /* 回执只在串口空闲时发送，控制动作无需等待回执。 */
        const bool running = car.mode == MODE_SPEED || car.mode == MODE_TURN;
        const char *status;
        if (!running) { status = "ERR NEED BALANCE"; }
        else if (key == '0') { command = key; status = "OK ZERO"; }
        else if (!control_ready(&pose)) { status = "ERR POSE"; }
        else if (car.tap) { status = "BUSY"; }
        else { command = key; status = "OK TAP"; }
        if (console_tx_ready())
        {
            snprintf(reply, sizeof(reply), "%s %c\r\n", status, key);
            answer = true;
        }
    }
    else if (!stop_ack && console_tx_ready() && console_read(line))
    {
        const bool busy = car.mode == MODE_SWEEP || test.stage == BENCH_WAIT ||
                          test.stage == BENCH_RUN || car.mode == MODE_FAULT;
        const bool idle = stopped && !auto_balance && !output.left && !output.right;
        command = tune_line(line, reply, &car, idle, busy);
        if (command == TUNE_SAVED)
        {
            command = 0;
            car = (Controller){.mode = MODE_IDLE};
            recal_begin(HAL_GetTick());
        }
        answer = true;
    }
    if (command && command != 'X') { stopped = false; }
    /* 架空测量和防倒架短测只能由 ST-Link 单次请求。串口 X 和其他命令优先取消。
     * 独立请求字不会覆盖串口中断刚刚收到的停机字符。 */
    const uint32_t request = sweep_request;
    if (request != 0U)
    {
        sweep_request = 0U;
    }
    const bool start_request = request == SWEEP_START || request == SWEEP_COMPARE ||
                               request == SWEEP_PAIR_KEY || request == SWEEP_PD_KEY ||
                               request == SWEEP_ONSET_KEY || request == SWEEP_KICK_KEY ||
                               request == SWEEP_REV_KEY || request == SWEEP_ALT_KEY ||
                               request == SWEEP_IND_KEY || request == GROUND_PD_KEY;
    const bool accepted = start_request && !recal_active() && !cal_failed && !answer && car.mode == MODE_IDLE && command == 0 &&
                          test.stage != BENCH_WAIT && test.stage != BENCH_RUN && oled_ready();
    if (accepted)
    {
        test = (Bench){0};
        sweep_begin(&sweep, HAL_GetTick());
        if (request == SWEEP_COMPARE) { sweep.profile = SWEEP_RAW_COMP; }
        if (request == SWEEP_PAIR_KEY) { sweep.profile = SWEEP_PAIR; }
        if (request == SWEEP_PD_KEY || request == GROUND_PD_KEY)
        {
            sweep.profile = request == GROUND_PD_KEY ? SWEEP_GROUND : SWEEP_RESPONSE;
            /* 诊断版的实验缓存已用于速度环记录。 */
            wheel_trace_reset();
        }
        if (request == SWEEP_ONSET_KEY) { sweep.profile = SWEEP_ONSET; }
        if (request == SWEEP_KICK_KEY) { sweep.profile = SWEEP_KICK; }
        if (request == SWEEP_REV_KEY) { sweep.profile = SWEEP_KICK_REV; }
        if (request == SWEEP_ALT_KEY) { sweep.profile = SWEEP_ALTERNATE; }
        if (request == SWEEP_IND_KEY)
        {
            sweep.profile = SWEEP_INDEPENDENT;
            wheel_trace_reset();
        }
        car = (Controller){.mode = MODE_SWEEP};
    }
    if (car.mode == MODE_SWEEP)
    {
        const char signal = sweep_signal(command, request, accepted);
        /* 先记录刚结束的测速窗，再计算下一周期输出。 */
        if (speed_ready && sweep.profile == SWEEP_INDEPENDENT)
        {
            wheel_trace_capture(sweep.driving ? (uint16_t)(sweep.step + 1U) : 0U);
        }
        const uint32_t now = HAL_GetTick();
        if (speed_ready && (sweep.profile == SWEEP_RESPONSE || sweep.profile == SWEEP_GROUND))
        {
            wheel_trace_pd((uint16_t)(now - sweep.started), output.left, output.right);
        }
        output = sweep_update(&sweep, &pose, speed, speed_ready, now,
                              oled_ready(), signal);
        if (sweep.result != SWEEP_ACTIVE)
        {
            car = (Controller){0};
        }
    }
    else if (test.stage == BENCH_WAIT || test.stage == BENCH_RUN)
    {
        output = bench_step(&test, &car, &pose, speed, HAL_GetTick(), oled_ready(), command);
    }
    else
    {
        /* 停机原因在待机页保留到明确清除，绝不靠超时自动恢复电机。 */
        if (command == 'X' || command == 'A' || command == 'B' || command == 'C')
        {
            sweep.result = SWEEP_NONE;
        }
        /* 上电自主平衡：一旦收到串口命令就交出手动控制，不再自动恢复，
         * 避免 X 停机被自动拉回平衡。调试插串口时退出手动语义。 */
        if (command != 0)
        {
            auto_balance = false;
        }
        const char previous = car.tap;
        const unsigned elapsed = car.tap_ms;
        const bool confirming = car.confirm_shock;
        const unsigned prior_hits = car.accel_hits;
        const unsigned outside_ms = control_ready(&pose) ? 0U : car.transient_ms + CONTROL_MS;
        const float previous_ref = car.target_rps;
        if (previous == 'W' || previous == 'S')
        {
            drive_history(previous, elapsed, &car, &pose, speed, output);
        }
        control_command(&car, command, &pose);
        if (!previous && (car.tap == 'W' || car.tap == 'S'))
        {
            drive_log_begin(car.tap, pose.angle_deg);
            drive_history(car.tap, 0, &car, &pose, speed, output);
        }
        output = control_step(&car, &pose, speed, speed_ready);
        if (command == 'X') { drive_report[0] = 0; }
        if (previous == 'W' || previous == 'S')
        {
            /* 对编码器平均轮速积分，得到近似净转数。包含起步反向的小幅调整。 */
            if (speed_ready) { wheel_turns += (speed.left_rps + speed.right_rps) * 0.5f * SPEED_DT; }
            drive_log_sample(elapsed, pose.angle_deg, wheel_turns);
            if (!car.tap)
            {
                /* flags 中 A/G/C 独立记录越界项，避免优先级遮住真正的触发条件。
                 * why 的加速度判定与 command.c 的 drive_allowed 一致，改用中值角，
                 * 否则会出现「车正常走完、回执却打印 ACCEL」的矛盾。 */
                const char *why = command == 'X' ? "STOP" : car.mode == MODE_IDLE ? "TILT" :
                    command == '0' ? "ZERO" : elapsed >= TAP_DRIVE_MS ? "DONE" :
                    fabsf(pose.angle_deg) > START_ANGLE_DEG ? "ANGLE" :
                    fabsf(pose.rate_dps) >= DRIVE_RATE_CUTOFF ? "RATE" :
                    fabsf(pose.accel_med_deg) >= DRIVE_ACCEL_HARD ? "ACCEL" :
                    confirming ? "CONFIRM" :
                    outside_ms >= DRIVE_CONFIRM_MS ? "PERSIST" :
                    fabsf(pose.accel_med_deg) >= DRIVE_ACCEL_CUTOFF && prior_hits ? "REPEAT" :
                    fabsf(pose.accel_med_deg) >= DRIVE_ACCEL_CUTOFF &&
                    (fabsf(pose.angle_deg) >= DRIVE_HOLD_ANGLE ||
                     fabsf(pose.rate_dps) >= DRIVE_HOLD_RATE) ? "COMBINED" : "PERSIST";
                snprintf(drive_report, sizeof(drive_report), "END %c %u ms %s rev100=%ld a10=%d g10=%d acc10=%d ref100=%d v100=%d flags=%c%c%c out=%u\r\n",
                         previous, elapsed, why, (long)(wheel_turns * 100.0f),
                         (int)(pose.angle_deg*10), (int)(pose.rate_dps*10),
                         (int)(pose.accel_deg*10), (int)(previous_ref*100),
                         (int)((speed.left_rps+speed.right_rps)*50),
                         fabsf(pose.angle_deg)>START_ANGLE_DEG ? 'A' : '-',
                         fabsf(pose.rate_dps)>=START_RATE_DPS ? 'G' : '-',
                         fabsf(pose.accel_deg)>START_ANGLE_DEG ? 'C' : '-', outside_ms);
                drive_log_end(why, HAL_GetTick(), pose.accel_deg, pose.rate_dps);
                tune_record_drive(drive_report);
                if (command == 'X') { drive_report[0] = 0; }
            }
        }
        else { wheel_turns = 0; }
        /* 自动平衡：倾倒保护退回 IDLE 后，扶正到可启动姿态时自动重新平衡。
         * 硬件故障（halted）不会走到这里，无需重复检查。 */
        if (auto_balance && car.mode == MODE_IDLE && control_ready(&pose))
        {
            car.mode = MODE_SPEED;
        }
        if (car.mode != MODE_IDLE)
        {
            test = (Bench){0};
        }
    }
    /* 正常待机允许第一次按键。运行、倒计时和故障时，复位只会重新待机。 */
    reset_allow_menu(car.mode == MODE_IDLE && test.stage != BENCH_WAIT && oled_ready());
    /* 倾倒保护退回 IDLE 而非锁死，这里只标记真正的硬件故障。 */
    fault = car.mode == MODE_FAULT ? "TILT" : "OK";
    if (car.mode == MODE_SWEEP || (car.mode == MODE_IDLE && sweep.result != SWEEP_NONE))
    {
        fault = sweep_status(&sweep);
    }

    /* 第四步：计算期间也可能发生超时，输出前再检查一次。 */
    if (!scheduler_overrun())
    {
        /* 正式平衡模式（MODE_ANGLE / MODE_SPEED）接入低速死区补偿：电机约需
         * 70‰ 才可靠起转，而直立环在小角度微调时输出仅几十‰，不补偿则电机
         * 对小幅修正完全无响应，表现为「反应慢、站不住、朝一边倒」。
         * 上电自动平衡进入 MODE_SPEED，必须同样补偿，否则电机完全不动。 */
        if (car.mode == MODE_ANGLE || car.mode == MODE_SPEED)
        {
            output = deadzone_wheels(output);
        }
        /* 在死区补偿后等量加减，不改变两轮平均指令。 */
        const MotorOutput base = output;
        output = wheel_sync_step(&sync_state, &car, &pose, speed, speed_ready, base);
        const MotorOutput synced = output;
        output = yaw_hold(&car, &pose, base, synced);
        motor_apply(output);
        /* 先执行停机或更新电机，再保存诊断数据。 */
        speed_trace_sample(HAL_GetTick(), &car, &pose, speed, output, speed_ready,
                           (int8_t)(synced.left - base.left), (int8_t)(output.left - synced.left));
        scheduler_control_done();
        if (stop_ack && console_tx_ready())
        {
            strcpy(reply,"OK STOP IDLE\r\n");
            stop_ack = false;
            answer = true;
        }
        else if (answer && !reply[0])
        {
            snprintf(reply, sizeof(reply), "MODE %d\r\n", (int)car.mode);
        }
        if (!answer && drive_report[0] && console_tx_ready())
        {
            strcpy(reply, drive_report);
            drive_report[0] = 0;
            answer = true;
        }
        if (answer) { console_send((uint8_t *)reply, (uint16_t)strlen(reply)); }
        /* 先完成采样和电机更新，剩余时间只刷新半行。 */
        display_update(car.mode, &pose, speed, output, fault, &test);
    }
}

/* 06 · 主循环轮询。优先处理超时，其次做控制，最后上报状态。 */
void app_poll(void)
{
    if (!halted && scheduler_overrun())
    {
        halt("OVERRUN");
    }
    if (!halted && scheduler_control_due())
    {
        run_control();
    }
    if (!recal_active() && !cal_failed && tune_stream() && scheduler_report_due())
    {
        telemetry_report(&car, &pose, speed, output, fault);
    }
}


