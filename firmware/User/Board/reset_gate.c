/**
 * @file    reset_gate.c
 * @brief   RESET 接的是 NRST。按下它会重启芯片，无法用 GPIO 读取按键。
 *
 * 01 · 只让两个校验字跨外部复位保留，控制器、积分和 PWM 仍按普通启动清零。
 * 链接脚本将 .reset_note 放在 .bss 之外。没有写 Flash，也不使用后备电池。
 */
#include "reset_gate.h"
#include "stm32f1xx_hal.h"

#define ASK_TAG       0x49B2D176UL
#define CONFIRM_TAG   0xC630AD85UL

static volatile uint32_t note[2] __attribute__((section(".reset_note")));

static void save_note(uint32_t value)
{
    note[0] = 0U; /* 先使旧标记失效。写到一半复位时默认回待机。 */
    note[1] = ~value;
    note[0] = value;
    __DSB();
}

/* 02 · 上电、掉电、软件复位、看门狗复位一律回待机。标记取出后立即清除。 */
BootChoice reset_take(void)
{
    const uint32_t flags = RCC->CSR;
    const uint32_t other = RCC_CSR_PORRSTF | RCC_CSR_SFTRSTF | RCC_CSR_IWDGRSTF |
                           RCC_CSR_WWDGRSTF | RCC_CSR_LPWRRSTF;
    const uint32_t value = note[0];
    const uint32_t check = note[1];
    save_note(0U);
    __HAL_RCC_CLEAR_RESET_FLAGS();
    if ((flags & RCC_CSR_PINRSTF) == 0U || (flags & other) != 0U || check != ~value)
    {
        return BOOT_IDLE;
    }
    if (value == ASK_TAG)
    {
        return BOOT_ASK;
    }
    return value == CONFIRM_TAG ? BOOT_TEST : BOOT_IDLE;
}

/* 03 · 正常待机只允许进入菜单。只有确认页已经送到 OLED 时才开放第二步。 */
void reset_allow_menu(bool allow)
{
    const uint32_t value = allow ? ASK_TAG : 0U;
    if (note[0] != value || note[1] != ~value)
    {
        save_note(value);
    }
}

void reset_allow_confirm(bool allow)
{
    save_note(allow ? CONFIRM_TAG : 0U);
}
