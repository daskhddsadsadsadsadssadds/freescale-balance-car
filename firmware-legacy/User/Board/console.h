/**
 * @file    console.h
 * @brief   USART3 单字符接收和异步发送。
 *
 * PB10 发，PB11 收，115200 8N1。命令解释由 Control/command.c 完成。
 */
#ifndef BALANCE_CONSOLE_H
#define BALANCE_CONSOLE_H

#include <stdbool.h>
#include <stdint.h>

bool console_start(void);

/** 取走一条待处理命令。没有命令时返回数值 0。 */
char console_take(void);

/** 发送尚未完成时，不可改写上一帧的缓冲区。 */
bool console_tx_ready(void);

/** 由调用者保存 data，直到下一次 console_tx_ready 返回 true。 */
void console_send(uint8_t *data, uint16_t size);

#endif /* BALANCE_CONSOLE_H */
