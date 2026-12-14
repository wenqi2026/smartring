#ifndef __BSP_USART_H
#define __BSP_USART_H

#include "stm32f10x.h"

/* 初始化 USART1（115200-8-N-1，接收中断）、TIM3 1ms 时基、RGB 灯、蜂鸣器、按键 */
void BSP_USART_Init(void);

/* 主循环任务：按键扫描、七色灯刷新、串口命令处理 */
void BSP_USART_Loop(void);

#endif
