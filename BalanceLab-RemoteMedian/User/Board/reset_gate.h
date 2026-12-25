/** @file reset_gate.h  识别复位来源，并在两次复位之间传递一次性选择。 */
#ifndef BALANCE_RESET_GATE_H
#define BALANCE_RESET_GATE_H

#include <stdbool.h>

typedef enum { BOOT_IDLE, BOOT_ASK, BOOT_TEST } BootChoice;

BootChoice reset_take(void);
void reset_allow_menu(bool allow);
void reset_allow_confirm(bool allow);

#endif
