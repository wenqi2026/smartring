/**
 ******************************************************************************
 * @file    bsp_ili9341_lcd.c
 * @brief   ILI9341 LCD low level driver over FSMC 16-bit (Board: STM32F103VET6)
 *
 *  FSMC Bank1 NOR/PSRAM1, NE1 = PD7, RS = A16 = PD11
 *  RD = PD4, WR = PD5, RST = PE1, BL = PD12 (active low)
 *  D0  = PD14  D1  = PD15  D2 = PD0   D3 = PD1
 *  D4  = PE7   D5  = PE8   D6 = PE9   D7 = PE10
 *  D8  = PE11  D9  = PE12  D10= PE13  D11= PE14
 *  D12 = PE15  D13 = PD8   D14= PD9   D15= PD10
 ******************************************************************************
 */

#include "stm32f10x.h"
#include "bsp_ili9341_lcd_emwin.h"
#include "bsp_dht11.h"

uint16_t lcdid = 0;

/* 临时诊断：轮询 USART1 发送字符串，用于定位 GUI_Init 卡死阶段 */
void LCD_DBG_SendStr(const char *s)
{
    while (*s != '\0')
    {
        while ((USART1->SR & USART_SR_TXE) == 0) {}
        USART1->DR = (uint8_t)(*s++);
    }
}

/* ------------------------- FSMC GPIO / bus init ------------------------- */

static void LCD_FSMC_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOD | RCC_APB2Periph_GPIOE, ENABLE);
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_FSMC, ENABLE);

    /* Data + control lines: alternate function push-pull */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_14 | GPIO_Pin_15 | GPIO_Pin_0 |
                                  GPIO_Pin_1  | GPIO_Pin_4  | GPIO_Pin_5  |
                                  GPIO_Pin_7  | GPIO_Pin_8  | GPIO_Pin_9  |
                                  GPIO_Pin_10 | GPIO_Pin_11;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOD, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_7 | GPIO_Pin_8 | GPIO_Pin_9  |
                                  GPIO_Pin_10 | GPIO_Pin_11 | GPIO_Pin_12 |
                                  GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15;
    GPIO_Init(GPIOE, &GPIO_InitStructure);

    /* Reset (PE1): general output push-pull */
    GPIO_InitStructure.GPIO_Pin  = GPIO_Pin_1;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_Init(GPIOE, &GPIO_InitStructure);

    /* Backlight (PD12): general output push-pull */
    GPIO_InitStructure.GPIO_Pin  = GPIO_Pin_12;
    GPIO_Init(GPIOD, &GPIO_InitStructure);
}

static void LCD_FSMC_Init(void)
{
    FSMC_NORSRAMInitTypeDef       FSMC_NORSRAMInitStructure;
    FSMC_NORSRAMTimingInitTypeDef FSMC_ReadWriteTiming;

    FSMC_ReadWriteTiming.FSMC_AddressSetupTime  = 0x0F;
    FSMC_ReadWriteTiming.FSMC_DataSetupTime    = 0x1F;
    FSMC_ReadWriteTiming.FSMC_BusTurnAroundDuration = 0;
    FSMC_ReadWriteTiming.FSMC_CLKDivision       = 0;
    FSMC_ReadWriteTiming.FSMC_DataLatency       = 0;
    FSMC_ReadWriteTiming.FSMC_AccessMode       = FSMC_AccessMode_A;

    FSMC_NORSRAMInitStructure.FSMC_Bank              = FSMC_Bank1_NORSRAM1;
    FSMC_NORSRAMInitStructure.FSMC_DataAddressMux    = FSMC_DataAddressMux_Disable;
    FSMC_NORSRAMInitStructure.FSMC_MemoryType       = FSMC_MemoryType_SRAM;
    FSMC_NORSRAMInitStructure.FSMC_MemoryDataWidth  = FSMC_MemoryDataWidth_16b;
    FSMC_NORSRAMInitStructure.FSMC_BurstAccessMode  = FSMC_BurstAccessMode_Disable;
    FSMC_NORSRAMInitStructure.FSMC_WaitSignalPolarity = FSMC_WaitSignalPolarity_Low;
    FSMC_NORSRAMInitStructure.FSMC_WaitSignalActive = FSMC_WaitSignalActive_BeforeWaitState;
    FSMC_NORSRAMInitStructure.FSMC_WriteOperation    = FSMC_WriteOperation_Enable;
    FSMC_NORSRAMInitStructure.FSMC_WaitSignal       = FSMC_WaitSignal_Disable;
    FSMC_NORSRAMInitStructure.FSMC_ExtendedMode     = FSMC_ExtendedMode_Disable;
    FSMC_NORSRAMInitStructure.FSMC_WriteBurst       = FSMC_WriteBurst_Disable;
    FSMC_NORSRAMInitStructure.FSMC_ReadWriteTimingStruct = &FSMC_ReadWriteTiming;
    FSMC_NORSRAMInitStructure.FSMC_WriteTimingStruct     = &FSMC_ReadWriteTiming;

    FSMC_NORSRAMInit(&FSMC_NORSRAMInitStructure);

    /* Enable NOR/SRAM bank1 */
    FSMC_NORSRAMCmd(FSMC_Bank1_NORSRAM1, ENABLE);
}

/* ------------------------------- low level ------------------------------ */

static void LCD_WriteReg(uint16_t reg)
{
    macFSMC_ILI9341_REG = reg;
}

static void LCD_WriteData(uint16_t data)
{
    macFSMC_ILI9341_RAM = data;
}

uint16_t ILI9341_ReadID(void)
{
    uint16_t id;
    LCD_WriteReg(0x04);
    (void)macFSMC_ILI9341_RAM;
    id  = (macFSMC_ILI9341_RAM & 0xFF) << 8;
    id |= (macFSMC_ILI9341_RAM & 0xFF);
    (void)macFSMC_ILI9341_RAM;
    return id;
}

uint8_t ILI9341_ReadReg(uint8_t reg)
{
    uint8_t v;
    LCD_WriteReg(reg);
    (void)macFSMC_ILI9341_RAM;                 /* dummy read */
    v = (uint8_t)(macFSMC_ILI9341_RAM & 0xFF);
    return v;
}

void ILI9341_WriteReg(uint8_t reg, uint8_t val)
{
    LCD_WriteReg(reg);
    LCD_WriteData(val);
}

/* ------------------------------- backlight ----------------------------- */

/* LCD_BL = PD12, active LOW. Drive low to turn the backlight on. */
void LCD_Backlight_On(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOD, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_12;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOD, &GPIO_InitStructure);

    GPIO_ResetBits(GPIOD, GPIO_Pin_12);   /* active low: on */
}

/* ----------------------------- controller init ------------------------- */

void ILI9341_Init(void)
{
    LCD_DBG_SendStr("ILI: gpio in\r\n");
    LCD_FSMC_GPIO_Init();
    LCD_DBG_SendStr("ILI: fsmc in\r\n");
    LCD_FSMC_Init();
    LCD_DBG_SendStr("ILI: reset\r\n");

    /* Hardware reset */
    GPIO_ResetBits(GPIOE, GPIO_Pin_1);
    DHT11_Delay_ms(10);
    LCD_DBG_SendStr("ILI: reset done\r\n");
    GPIO_SetBits(GPIOE, GPIO_Pin_1);
    DHT11_Delay_ms(10);

    /* Backlight on (PD12 active low) */
    LCD_Backlight_On();

    /* Power control: write command once, then all parameter bytes */
    LCD_WriteReg(0xCF);
    LCD_WriteData(0x00); LCD_WriteData(0xC1); LCD_WriteData(0x30);

    LCD_WriteReg(0xED);
    LCD_WriteData(0x64); LCD_WriteData(0x03); LCD_WriteData(0x12); LCD_WriteData(0x81);

    LCD_WriteReg(0xCB);
    LCD_WriteData(0x39); LCD_WriteData(0x2C); LCD_WriteData(0x00); LCD_WriteData(0x34); LCD_WriteData(0x02);

    LCD_WriteReg(0xF7);
    LCD_WriteData(0x20);

    LCD_WriteReg(0xEA);
    LCD_WriteData(0x00); LCD_WriteData(0x00);

    LCD_WriteReg(0xC0);
    LCD_WriteData(0x23);

    LCD_WriteReg(0xC1);
    LCD_WriteData(0x10);

    LCD_WriteReg(0xC5);
    LCD_WriteData(0x22); LCD_WriteData(0x35);

    LCD_WriteReg(0xC7);
    LCD_WriteData(0x00);

    LCD_WriteReg(0x36);
    LCD_WriteData(0x40);   /* MX=1, MY=0, BGR=0: 修正左右镜像，RGB 颜色正常（蓝色不再变红） */

    LCD_WriteReg(0x3A);
    LCD_WriteData(0x55);

    LCD_WriteReg(0xB1);
    LCD_WriteData(0x00); LCD_WriteData(0x18);

    LCD_WriteReg(0xB6);
    LCD_WriteData(0x08); LCD_WriteData(0x82); LCD_WriteData(0x27);

    LCD_WriteReg(0xF2);
    LCD_WriteData(0x00);

    LCD_WriteReg(0x26);
    LCD_WriteData(0x01);

    /* Gamma positive */
    LCD_WriteReg(0xE0);
    LCD_WriteData(0x0F); LCD_WriteData(0x31); LCD_WriteData(0x2B);
    LCD_WriteData(0x0C); LCD_WriteData(0x0E); LCD_WriteData(0x08);
    LCD_WriteData(0x4E); LCD_WriteData(0xF1); LCD_WriteData(0x37);
    LCD_WriteData(0x07); LCD_WriteData(0x10); LCD_WriteData(0x03);
    LCD_WriteData(0x0E); LCD_WriteData(0x09); LCD_WriteData(0x00);

    /* Gamma negative */
    LCD_WriteReg(0xE1);
    LCD_WriteData(0x00); LCD_WriteData(0x0E); LCD_WriteData(0x14);
    LCD_WriteData(0x03); LCD_WriteData(0x11); LCD_WriteData(0x07);
    LCD_WriteData(0x31); LCD_WriteData(0xC1); LCD_WriteData(0x48);
    LCD_WriteData(0x08); LCD_WriteData(0x0F); LCD_WriteData(0x0C);
    LCD_WriteData(0x31); LCD_WriteData(0x36); LCD_WriteData(0x0F);

    LCD_WriteReg(0x11);          /* Sleep out */
    DHT11_Delay_ms(120);
    LCD_WriteReg(0x29);         /* Display on */

    lcdid = ILI9341_ReadID();
}
