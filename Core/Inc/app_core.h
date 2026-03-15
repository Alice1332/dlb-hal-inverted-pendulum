#ifndef APP_CORE_H
#define APP_CORE_H

#include "main.h"

/* 初始化控制核心并启动运行时服务。 */
void App_Core_Init(void);
/* 在主循环中执行非实时任务。 */
void App_Core_Loop(void);
/* 1kHz 控制节拍回调（由 HAL 定时器中断转发）。 */
void App_Core_OnTimElapsed(TIM_HandleTypeDef *htim);
/* 串口单字节接收回调（由 HAL 串口中断转发）。 */
void App_Core_OnUartRx(UART_HandleTypeDef *huart);
/* 串口错误回调，用于恢复接收中断链路。 */
void App_Core_OnUartError(UART_HandleTypeDef *huart);

#endif
