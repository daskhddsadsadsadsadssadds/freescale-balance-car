#ifndef BALANCE_CONSOLE_H
#define BALANCE_CONSOLE_H
#include <stdbool.h>
#include <stdint.h>
#define LINE_SIZE 48
bool console_start(void);
bool console_stop(void);
char console_motion(void);
bool console_read(char *line);
bool console_tx_ready(void);
void console_send(uint8_t *data, uint16_t size);
#endif
