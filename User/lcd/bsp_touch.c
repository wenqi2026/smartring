/**
 ******************************************************************************
 * @file    bsp_touch.c
 * @brief   TSC2046 / ADS7846 resistive touch driver, bit-banged SPI.
 *          See bsp_touch.h for pin assignment.
 ******************************************************************************
 */

#include "bsp_touch.h"

/* ------------------------------ pin mapping ----------------------------- */
#define T_CLK_PORT    GPIOE
#define T_CLK_PIN     GPIO_Pin_0
#define T_DIN_PORT    GPIOE
#define T_DIN_PIN     GPIO_Pin_2
#define T_DOUT_PORT   GPIOE
#define T_DOUT_PIN    GPIO_Pin_3
#define T_CS_PORT     GPIOD
#define T_CS_PIN      GPIO_Pin_13
#define T_IRQ_PORT    GPIOE
#define T_IRQ_PIN     GPIO_Pin_4

/*
 * TSC2046 / ADS7846 channel command byte (12-bit, differential reference):
 *   S=1, A2 A1 A0 channel, MODE=0 (12-bit), SER/DFR=0 (diff), PD1 PD0=0
 *   X+ : A2 A1 A0 = 1 0 0  -> 0x90
 *   Y+ : A2 A1 A0 = 0 1 1  -> 0xD0
 */
#define CMD_MEAS_X    0x90
#define CMD_MEAS_Y    0xD0

/* ------------------------------ GPIO init ------------------------------ */

static void TSC2046_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOE | RCC_APB2Periph_GPIOD, ENABLE);

    /* SCLK / DIN / CS# : general output push-pull */
    GPIO_InitStructure.GPIO_Pin   = T_CLK_PIN | T_DIN_PIN | T_CS_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(T_CLK_PORT, &GPIO_InitStructure);   /* PE0, PE2 */
    GPIO_Init(T_CS_PORT, &GPIO_InitStructure);    /* PD13 */

    /* DOUT : floating input */
    GPIO_InitStructure.GPIO_Pin  = T_DOUT_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(T_DOUT_PORT, &GPIO_InitStructure);

    /* PENIRQ : pull-up input (active low) */
    GPIO_InitStructure.GPIO_Pin  = T_IRQ_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(T_IRQ_PORT, &GPIO_InitStructure);

    /* Idle state: CS# high, SCLK low */
    GPIO_SetBits(T_CS_PORT, T_CS_PIN);
    GPIO_ResetBits(T_CLK_PORT, T_CLK_PIN);
}

void TOUCH_Init(void)
{
    TSC2046_GPIO_Init();
}

/* ------------------------------ low level ------------------------------ */

uint8_t TOUCH_Pressed(void)
{
    return (GPIO_ReadInputDataBit(T_IRQ_PORT, T_IRQ_PIN) == Bit_RESET) ? 1 : 0;
}

/*
 * Issue one channel command and read the 12-bit ADC result.
 * SPI mode 0 (CPOL=0, CPHA=0), MSB first.
 */
static uint16_t TSC2046_ReadAdc(uint8_t cmd)
{
    uint8_t  i;
    uint16_t adc = 0;

    GPIO_ResetBits(T_CS_PORT, T_CS_PIN);

    /* 8-bit command, MSB first */
    for (i = 0; i < 8; i++)
    {
        if (cmd & 0x80)
        {
            GPIO_SetBits(T_DIN_PORT, T_DIN_PIN);
        }
        else
        {
            GPIO_ResetBits(T_DIN_PORT, T_DIN_PIN);
        }
        cmd <<= 1;

        GPIO_SetBits(T_CLK_PORT, T_CLK_PIN);
        GPIO_ResetBits(T_CLK_PORT, T_CLK_PIN);
    }

    /* 12-bit result, MSB first */
    for (i = 0; i < 12; i++)
    {
        GPIO_SetBits(T_CLK_PORT, T_CLK_PIN);
        adc <<= 1;
        if (GPIO_ReadInputDataBit(T_DOUT_PORT, T_DOUT_PIN) == Bit_SET)
        {
            adc |= 1;
        }
        GPIO_ResetBits(T_CLK_PORT, T_CLK_PIN);
    }

    GPIO_SetBits(T_CS_PORT, T_CS_PIN);
    return adc;
}

uint16_t TOUCH_ReadX(void)
{
    if (!TOUCH_Pressed())
    {
        return 0xFFFF;
    }
    return TSC2046_ReadAdc(CMD_MEAS_X);
}

uint16_t TOUCH_ReadY(void)
{
    if (!TOUCH_Pressed())
    {
        return 0xFFFF;
    }
    return TSC2046_ReadAdc(CMD_MEAS_Y);
}
