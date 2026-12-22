#ifndef __BSP_ILI9341_LCD_EMWIN_H
#define __BSP_ILI9341_LCD_EMWIN_H

#include "stm32f10x.h"

/* Physical display size, ILI9341 240x320 */
#define macILI9341_Default_Max_Width    240
#define macILI9341_Default_Max_Heigth   320

/*
 * FSMC Bank1 NOR/PSRAM1 (NE1), RS connected to A16.
 * 16-bit bus: FSMC_A16 maps to HADDR[17], so A16=1 -> byte offset 0x20000.
 * REG  : A16 = 0 -> 0x60000000
 * RAM  : A16 = 1 -> 0x60020000
 * Backlight LCD_BL = PD12, active LOW (drive low to turn on).
 */
#define macFSMC_ILI9341_REG   (*(volatile uint16_t *)0x60000000)
#define macFSMC_ILI9341_RAM   (*(volatile uint16_t *)0x60020000)

#define LCDID_ILI9341     0x9341
#define LCDID_ST7789V     0x7789

extern uint16_t lcdid;

void     ILI9341_Init(void);
uint16_t ILI9341_ReadID(void);
uint8_t  ILI9341_ReadReg(uint8_t reg);
void     ILI9341_WriteReg(uint8_t reg, uint8_t val);
void     LCD_Backlight_On(void);   /* PD12 active-low: drive low to light BL */

#endif /* __BSP_ILI9341_LCD_EMWIN_H */
