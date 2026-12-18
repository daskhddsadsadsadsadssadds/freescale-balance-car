/**
 * @file    display.c
 * @brief   OLED 状态页。布局和文字在这里修改，I2C 传输由 Board/oled.c 负责。
 */
#include "display.h"
#include "oled.h"
#include <stdio.h>
#include <string.h>

/* 01 · 启动和故障独立显示。即使校准失败、定时器没有启动，仍能看到原因。 */
static OledText screen;
static bool new_frame = true;

void display_start(void)
{
    screen = (OledText){.line = {
        "     BALANCE LAB", "---------------------", "",
        "    CALIBRATING", "    KEEP UPRIGHT", "    HOLD STILL", "", "    MOTORS OFF"
    }};
    oled_start(&screen);
}

/* 菜单只在 PWM 尚未启动时出现。第二次复位是独立确认。 */
void display_confirm(void)
{
    screen = (OledText){.line = {
        "BENCH TEST  /  10 SEC", "---------------------", "WHEELS OFF GROUND",
        "KEEP HANDS CLEAR", "", "RESET TO CONFIRM", "WAIT 8 SEC TO CANCEL", "MOTORS OFF"
    }};
    oled_stopped(&screen);
}

void display_fault(const char *reason)
{
    screen = (OledText){.line = {
        "BALANCE LAB   STOPPED", "---------------------", "",
        "", "", "CHECK HARDWARE", "THEN PRESS RESET", "PWM     0       0"
    }};
    snprintf(screen.line[2], sizeof(screen.line[2]), "ERROR  %s", reason);
    if (strcmp(reason, "CAL") == 0)
    {
        strcpy(screen.line[4], "KEEP UPRIGHT");
        strcpy(screen.line[5], "HOLD STILL 2 SEC");
    }
    oled_stopped(&screen);
}

/* 02 · 不在单片机上使用浮点 printf。先保留符号，再拆开整数和小数部分。
 * 例如 -0.5 度换算为 -5，单独处理符号可避免显示成 +0.5。 */
static void angle_line(char *line, const char *name, float value, const char *unit)
{
    const int scaled = (int)(value * 10.0f);
    const int magnitude = scaled < 0 ? -scaled : scaled;
    snprintf(line, OLED_COLS + 1U, "%-5s %c%3d.%d %s", name,
             scaled < 0 ? '-' : '+', magnitude / 10, magnitude % 10, unit);
}

/* 03 · 只在一屏开始时复制一次数据，让同一屏的左右轮速来自同一次测量。 */
void display_update(ControlMode mode, const Attitude *pose, WheelSpeed speed,
                    MotorOutput output, const char *fault, const Bench *test)
{
    static const char *const modes[] = {"IDLE", "ANGLE", "SPEED", "TURN", "STOP", "SWEEP"};
    if (new_frame)
    {
        screen = (OledText){0};
        const size_t width = sizeof(screen.line[0]);
        snprintf(screen.line[0], width, "BALANCE LAB  %s", modes[mode]);
        snprintf(screen.line[1], width, "STATE  %s", fault);
        angle_line(screen.line[2], "PITCH", pose->angle_deg, "deg");
        angle_line(screen.line[3], "RATE", pose->rate_dps, "deg/s");
        strcpy(screen.line[4], "          L      R");
        snprintf(screen.line[5], width, "RPM  %6d %6d",
                 (int)(speed.left_rps * 60.0f), (int)(speed.right_rps * 60.0f));
        snprintf(screen.line[6], width, "PWM  %6d %6d", output.left, output.right);
        if (test->stage == BENCH_WAIT || test->stage == BENCH_RUN)
        {
            snprintf(screen.line[1], width, "%s %2us", bench_hint(test), test->seconds);
            strcpy(screen.line[7], "RESET TO STOP");
        }
        else
        {
            if (mode == MODE_IDLE && test->stage != BENCH_OFF)
            {
                snprintf(screen.line[1], width, "%s / MOTORS OFF", bench_hint(test));
            }
            strcpy(screen.line[7], mode == MODE_IDLE ? "RESET FOR TEST" :
                   mode == MODE_FAULT ? "STOP  /  X TO RESET" : "RUN   /  X TO STOP");
        }
    }
    new_frame = oled_step(&screen);
}
