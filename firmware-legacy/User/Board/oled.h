/**
 * @file    oled.h
 * @brief   SSD1306 文本屏。每行最多 21 个 ASCII 字符，共 8 行。
 */
#ifndef BALANCE_OLED_H
#define BALANCE_OLED_H

#include <stdbool.h>
#include <stdint.h>

#define OLED_ROWS       8U
#define OLED_COLS       21U

typedef struct
{
    char line[OLED_ROWS][OLED_COLS + 1U]; /* 每行多留一个字符串结束符 */
} OledText;

/** 初始化并显示第一屏，只在启动控制定时器之前调用。 */
void oled_start(const OledText *screen);
bool oled_ready(void);

/** 一次更新半行。返回 true 表示一整屏已发完，可以换下一帧。 */
bool oled_step(const OledText *screen);

/** 故障停机后立即显示整屏，即使调度器没有启动也能使用。 */
void oled_stopped(const OledText *screen);

#endif /* BALANCE_OLED_H */
