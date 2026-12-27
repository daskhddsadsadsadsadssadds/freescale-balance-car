/* 主机测试桩。仅在 Tests/run_hc05.cmd 的包含路径内。 */
typedef struct { int gState,RxState; } UART_HandleTypeDef;
static UART_HandleTypeDef huart3;
#define HAL_OK 0
#define HAL_UART_STATE_READY 0
#define HAL_UART_Receive_IT(u,p,n) 0
#define HAL_UART_Transmit_IT(u,p,n) ((void)(p),(void)(n),0)
#define __get_PRIMASK() 0U
#define __disable_irq() ((void)0)
#define __set_PRIMASK(m) ((void)(m))
