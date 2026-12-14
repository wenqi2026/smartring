#ifndef __BSP_EXTI_H
#define __BSP_EXTI_H

#include "stm32f10x.h"

/* 初始化 RGB 灯、蜂鸣器、按键外部中断和 1ms 系统时基 */
void BSP_Init(void);

/* 主循环任务：处理按键事件、刷新 RGB 灯色 */
void BSP_Loop(void);

/* SysTick 中断服务函数里调用，1ms 加 1 */
void Time_Tick(void);

#endif
