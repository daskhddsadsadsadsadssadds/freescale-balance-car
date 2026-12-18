/**
 * @file    console.c
 * @brief   USART3 串口驱动。接收用中断，命令由主循环取走。
 *
 * 只缓存一个字符。收到 X 时可覆盖未处理的普通命令，避免停机命令排队。
 */
#include "console.h"
#include "usart.h"


/* 01 · HAL 写入 rx_byte，中断通过 pending 把字节交给主循环。 */
static uint8_t rx_byte;
static volatile char pending;

bool console_start(void)
{
    return HAL_UART_Receive_IT(&huart3, &rx_byte, 1U) == HAL_OK;
}

/* 02 · 每次收满一个字节必须重新启动下一次接收 ---------------------------- */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart == &huart3)
    {
        /* 单字符协议。急停优先，其余指令逐个发送，忽略行尾。 */
        if (rx_byte == 'X' || (pending == 0 && rx_byte != '\r' && rx_byte != '\n'))
        {
            pending = (char)rx_byte;
        }
        if (!console_start())
        {
            pending = 'X';
        }
    }
}

/* 03 · 通信异常优先请求停机。接收器空闲时才重新挂接。 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart == &huart3)
    {
        pending = 'X';
        if (uart->RxState == HAL_UART_STATE_READY)
        {
            (void)console_start();
        }
    }
}

/* 04 · 读出和清零必须连在一起，否则中途收到的新命令可能被清掉。 */
char console_take(void)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const char result = pending;
    pending = 0;
    __set_PRIMASK(mask);  /* 恢复原来的中断状态 */
    return result;
}

/* 05 · 非阻塞发送，避免在高速控制循环里等待整行数据发送完毕。 */
bool console_tx_ready(void)
{
    return huart3.gState == HAL_UART_STATE_READY;
}

void console_send(uint8_t *data, uint16_t size)
{
    (void)HAL_UART_Transmit_IT(&huart3, data, size);
}
