/**
 * @file    scheduler.c
 * @brief   TIM4 提供 1 ms 时基，分出姿态、轮速及状态报告三个周期。
 *
 * 超时检测依赖 TIM4 中断继续运行。它与串口心跳超时是两项独立检查。
 */
#include "scheduler.h"
#include "car_config.h"
#include "motor.h"
#include "tim.h"

/* 01 · 这些值在主循环和中断之间共享，使用 volatile 保证每次实际读写。 */
static volatile uint32_t tick_ms;
static volatile uint32_t last_completed;
static volatile bool overrun;

/* 02 · TIM4 定时中断。计时和紧急关闭 PWM 之外的工作放回主循环。 */
bool scheduler_start(void)
{
    /* 初始化计数器可能产生更新标志，先清掉再开放中断。 */
    __HAL_TIM_CLEAR_FLAG(&htim4, TIM_FLAG_UPDATE);
    return HAL_TIM_Base_Start_IT(&htim4) == HAL_OK;
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *timer)
{
    if (timer != &htim4)
    {
        return;
    }

    ++tick_ms;
    /* 连续两个控制周期没有完成更新，禁止电机一直保持上一条指令。 */
    if (!overrun && tick_ms - last_completed >= 2U * CONTROL_MS)
    {
        overrun = true;
        motor_disable_pwm();
    }
}

bool scheduler_overrun(void)
{
    return overrun;
}

void scheduler_control_done(void)
{
    last_completed = tick_ms;
}

/* 03 · 10 ms 姿态控制。无符号时间差也能处理毫秒计数回绕。 */
bool scheduler_control_due(void)
{
    static uint32_t last_control;
    if (tick_ms - last_control < CONTROL_MS)
    {
        return false;
    }
    /* 以原定的采样点为基准，避免把主循环延迟逐次加到周期里。 */
    last_control += CONTROL_MS;
    return true;
}

/* 04 · 50 ms 轮速采样。这个函数只能在每次姿态任务中调用一次。 */
bool scheduler_speed_due(void)
{
    static unsigned divider;
    if (++divider < SPEED_DIVIDER)
    {
        return false;
    }
    divider = 0U;
    return true;
}

/* 05 · 100 ms 串口报告。使用系统时基，TIM4 启动失败时仍能报告原因。 */
bool scheduler_report_due(void)
{
    static uint32_t last_report;
    const uint32_t now = HAL_GetTick();
    if (now - last_report < REPORT_MS)
    {
        return false;
    }
    last_report = now;
    return true;
}
