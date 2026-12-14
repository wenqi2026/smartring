/******************************************************************************
 * 文件名   ：main.c
 * 开发板   ：野火 STM32-F103-指南者（STM32F103VET6，72MHz）
 * 库       ：STM32F10x 标准外设库 V3.5.0
 *
 * 功能     ：
 *   串口中断实验（本次）：
 *     K1（PA0） 按下 -> RGB 七色灯连续循环；再按一下 -> 熄灭
 *     K2（PC13）按下 -> 蜂鸣器常鸣；再按一下 -> 停止
 *     USART1（PA9/PA10，115200）接收中断：收到什么回什么（echo）
 *     串口命令：'1' 切换灯  '2' 切换蜂鸣器  'h' 打印帮助
 *
 * 说明     ：
 *   初始化、中断、状态机全部放在 bsp_usart.c / bsp_usart.h 中，
 *   本文件只保留入口。工程里另外保留了上次的外部中断实验（bsp_exti.c），
 *   用下面的 DEMO_USART 宏切换：1 = 串口实验，0 = 外部中断实验。
 ******************************************************************************/

#include "stm32f10x.h"

#define DEMO_USART      1       /* 1：串口中断实验；0：外部中断实验 */

#if (DEMO_USART != 0)
#include "bsp_usart.h"
#else
#include "bsp_exti.h"
#endif

int main(void)
{
#if (DEMO_USART != 0)
    BSP_USART_Init();           /* 串口、时基、灯、蜂鸣器、按键初始化 */

    while (1)
    {
        BSP_USART_Loop();       /* 按键扫描、七色刷新、串口命令处理 */
    }
#else
    BSP_Init();

    while (1)
    {
        BSP_Loop();
    }
#endif
}
