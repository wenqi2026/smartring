/**
 ******************************************************************************
 * @file    bsp_touch.h
 * @brief   Resistive touch panel (TSC2046 / ADS7846) bit-banged SPI driver
 *          Board: 野火指南者 STM32F103VET6, ILI9341 240x320
 *
 *  JP8 触摸接口 (schematic MCU side, LCD_TP net names):
 *    T_CLK  = PE0  (output, SPI SCLK)
 *    T_DIN  = PE2  (output, host -> chip MOSI)
 *    T_DOUT = PE3  (input , chip -> host MISO)
 *    T_CS#  = PD13 (output, chip select, active low)
 *    T_IRQ  = PE4  (input , PENIRQ, active low)
 ******************************************************************************
 */

#ifndef __BSP_TOUCH_H
#define __BSP_TOUCH_H

#include "stm32f10x.h"

void     TOUCH_Init(void);
uint8_t  TOUCH_Pressed(void);   /* 1 = panel touched (PENIRQ low) */
uint16_t TOUCH_ReadX(void);      /* 12-bit X ADC, 0xFFFF when released */
uint16_t TOUCH_ReadY(void);      /* 12-bit Y ADC, 0xFFFF when released */

#endif /* __BSP_TOUCH_H */
