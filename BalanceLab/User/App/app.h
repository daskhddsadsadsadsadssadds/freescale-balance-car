/**
 * @file    app.h
 * @brief   供 CubeMX 的 main.c 调用的两个入口。
 *
 * main.c 只负责芯片启动和外设初始化。具体业务的调用顺序见 app.c。
 */
#ifndef BALANCE_APP_H
#define BALANCE_APP_H

/** 所有 MX_*_Init 完成后、进入主循环前调用一次。 */
void app_init(void);

/** 主循环反复调用，不能在两次调用之间加入长时间的 HAL_Delay。 */
void app_poll(void);

#endif /* BALANCE_APP_H */
