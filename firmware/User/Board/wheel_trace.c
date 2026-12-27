/** @file wheel_trace.c  将测速周期与硬件读数对齐，供停机后离线分析。 */
#include "wheel_trace.h"
#include "encoder.h"
#include "tim.h"

/* 15 秒内最多 300 次测速，包含停稳等待。每行 16 字节。 */
static volatile uint16_t wheel_trace[300][8];
static volatile uint32_t trace_count;

void wheel_trace_reset(void)
{
    trace_count = 0U;
}

void wheel_trace_capture(uint16_t trial)
{
    if (trace_count >= 300U) { return; }
    volatile uint16_t *row = wheel_trace[trace_count];
    /* 0 表示等待停稳，1 到 8 对应上一个控制周期仍在执行的实验编号。 */
    row[0] = trial;
    encoder_snapshot(&row[1], &row[2]);
    row[3] = (uint16_t)TIM1->CCR1;
    row[4] = (uint16_t)TIM1->CCR4;
    /* 方向位从输入寄存器读引脚电平。低位 IN1，高位 IN2。 */
    row[5] = (uint16_t)(GPIOB->IDR & 3U);
    row[6] = (uint16_t)((GPIOA->IDR >> 9U) & 3U);
    /* 位 0、1、2、3 分别为计数、主输出、左通道、右通道使能。 */
    row[7] = (uint16_t)(((TIM1->CR1 & TIM_CR1_CEN) ? 1U : 0U) |
                        ((TIM1->BDTR & TIM_BDTR_MOE) ? 2U : 0U) |
                        ((TIM1->CCER & TIM_CCER_CC1E) ? 4U : 0U) |
                        ((TIM1->CCER & TIM_CCER_CC4E) ? 8U : 0U));
    ++trace_count;
}

/* 响应模式首列为时间。方向字的高字节保存此前已下发的有符号指令，
 * 低字节仍为实测引脚状态，避免拿下一周期指令核对上一周期寄存器。 */
void wheel_trace_pd(uint16_t elapsed, int16_t left, int16_t right)
{
    const uint32_t i = trace_count;
    if (i >= 300U) { return; }
    wheel_trace_capture(elapsed);
    wheel_trace[i][5] |= (uint16_t)((uint8_t)left << 8);
    wheel_trace[i][6] |= (uint16_t)((uint8_t)right << 8);
}
