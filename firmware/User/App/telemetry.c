/**
 * @file    telemetry.c
 * @brief   把控制数据转换成电脑端可读的文本。
 *
 * 角度与角速度放大 10 倍，轮速放大 100 倍，减少串口浮点格式化开销。
 */
#include "telemetry.h"
#include "console.h"
#include <stdio.h>

/* 发送在函数返回后仍会继续，缓冲区要保留到发送结束。 */
static char line[128];

void telemetry_report(const Controller *car, const Attitude *pose, WheelSpeed speed,
                      MotorOutput output, const char *fault)
{
    /* 发送期间缓冲区归 UART 使用。串口忙时跳过本帧，不阻塞控制周期。 */
    if (!console_tx_ready())
    {
        return;
    }
    /* 例如 a10=25 为 +2.5°，l100=-80 为左轮反向 0.80 转/秒。 */
    const int count = snprintf(line, sizeof(line),
        "m=%d a10=%d acc10=%d g10=%d l100=%d r100=%d t10=%d pwm=%d,%d err=%s\r\n",
        (int)car->mode, (int)(pose->angle_deg * 10), (int)(pose->accel_deg * 10),
        (int)(pose->rate_dps * 10), (int)(speed.left_rps * 100),
        (int)(speed.right_rps * 100), (int)(car->target_deg * 10),
        output.left, output.right, fault);
    /* snprintf 返回希望写入的长度，超过缓冲区的残缺行不发送。 */
    if (count > 0 && (size_t)count < sizeof(line))
    {
        console_send((uint8_t *)line, (uint16_t)count);
    }
}
