/**
 * @file    console.c
 * @brief   蓝牙（HC-05）串口接收，USART3，PB10 TX / PB11 RX，9600 8N1。
 *
 * 这是「中断 + 主循环协作」的典型范例，核心原则是：**中断只收、主循环才解析**。
 *
 * 数据流分两路，互不干扰：
 *   1. 点动按键（W/S/L/R/0/X 单字符）——中断里只记一个 `motion` 标志，
 *      主循环每次取走；X 用独立的 `stop` 标志，优先级最高。
 *   2. 调参文本（SET/GET/SAVE/HELP 等多字符命令）——中断把一行收进一个
 *      5 槽的环形缓冲区 `lines[]`，主循环用 console_read 逐条取出解析。
 *
 * 为什么中断里绝不解析浮点数、绝不打印？因为串口中断优先级高，中断里干重活
 * 会打断 10ms 的控制周期，让车失去平衡。所以中断只做「收字符、进缓冲区」这件
 * 最轻的事，真正的命令解析留给主循环的空闲时间。
 */
#include "console.h"
#include "usart.h"
#include <string.h>

static uint8_t rx;
static volatile bool stop;
/* 点动只留一条，松开目标的 0 优先。调参回复发送期间也能及时停止。 */
static volatile char motion;
char console_motion(void)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const char key = stop ? 0 : motion;
    motion = 0;
    __set_PRIMASK(mask);
    return key;
}
static char lines[5][LINE_SIZE];
static volatile unsigned head, tail;
static unsigned len;
static bool discard;

bool console_start(void)
{
    return HAL_UART_Receive_IT(&huart3,&rx,1)==HAL_OK;
}

/* 丢弃尚未执行的命令，避免停机后旧的启动命令继续生效。 */
static void request_stop(void)
{
    stop = true;
    motion = 0;
    tail = head;
    len = 0;
}

static void receive(uint8_t ch)
{
    if (ch=='X' || ch=='x')
    {
        if (len!=0) { discard = true; }
        request_stop();
        return;
    }
    if (ch=='\r' || ch=='\n')
    {
        /* 只认完整单字母行，SET SPEED 等文本里的 S 不会触发倒车。 */
        if (!discard && len == 1 && strchr("WSLRwslr0", lines[head][0]))
        {
            char key = lines[head][0];
            if (key >= 'a') { key = (char)(key - 'a' + 'A'); }
            if (!stop && (key == '0' || !motion)) { motion = key; }
            len = 0;
            return;
        }
        if (len || discard)
        {
            unsigned next = (head+1U)%5U;
            if (next==tail) { request_stop(); }
            else
            {
                if (discard) { strcpy(lines[head],"?"); }
                else { lines[head][len]=0; }
                head=next;
            }
        }
        len=0;
        discard=false;
        return;
    }
    if (ch=='\t') { ch=' '; }
    if (len>=LINE_SIZE-1 || ch<32 || ch>126) { discard=true; }
    if (!discard) { lines[head][len++]=(char)ch; }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart!=&huart3) { return; }
    receive(rx);
    if (!console_start()) { request_stop(); discard=true; }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart==&huart3)
    {
        request_stop();
        discard=true;
        if (uart->RxState==HAL_UART_STATE_READY) { (void)console_start(); }
    }
}

bool console_stop(void)
{
    const uint32_t mask=__get_PRIMASK();
    __disable_irq();
    bool result=stop;
    if (result) { tail=head; if (len) { discard=true; } }
    stop=false;
    __set_PRIMASK(mask);
    return result;
}

bool console_read(char *line)
{
    const uint32_t mask=__get_PRIMASK();
    __disable_irq();
    bool ok=!stop && tail!=head;
    if (ok)
    {
        memcpy(line,lines[tail],LINE_SIZE);
        tail=(tail+1U)%5U;
    }
    __set_PRIMASK(mask);
    return ok;
}

bool console_tx_ready(void) { return huart3.gState==HAL_UART_STATE_READY; }
void console_send(uint8_t *data,uint16_t size)
{
    (void)HAL_UART_Transmit_IT(&huart3,data,size);
}
