#ifndef __BSP_EXTI_H
#define __BSP_EXTI_H

#include "stm32f10x.h"

/* 初始化 RGB 灯、蜂鸣器、按键外部中断和 TIM2 1ms 时基 */
void BSP_Init(void);

/* 主循环任务：处理按键事件、刷新 RGB 灯色 */
void BSP_Loop(void);

#endif
