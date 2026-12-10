#include "rgb.h"
#include "delay.h"

void RGB_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    GPIO_InitStruct.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_5;
    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStruct);
    //¹²ÑôÄ¬ÈÏÏ¨Ãð
    GPIO_SetBits(GPIOB, GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_5);
}

void RGB_Color(uint8_t color)
{
    uint8_t r,g,b;
    switch(color)
    {
        case 0: r=0;g=0;b=0; break;
        case 1: r=1;g=0;b=0; break;
        case 2: r=0;g=1;b=0; break;
        case 3: r=1;g=1;b=0; break;
        case 4: r=0;g=0;b=1; break;
        case 5: r=1;g=0;b=1; break;
        case 6: r=0;g=1;b=1; break;
        case 7: r=1;g=1;b=1; break;
        default:r=0;g=0;b=0; break;
    }
    if(r) GPIO_ResetBits(GPIOB, GPIO_Pin_5);
    else  GPIO_SetBits(GPIOB, GPIO_Pin_5);

    if(g) GPIO_ResetBits(GPIOB, GPIO_Pin_0);
    else  GPIO_SetBits(GPIOB, GPIO_Pin_0);

    if(b) GPIO_ResetBits(GPIOB, GPIO_Pin_1);
    else  GPIO_SetBits(GPIOB, GPIO_Pin_1);
}

void RGB_AllColor(void)
{
    for(uint8_t i = 1; i <= 7; i++)
    {
        RGB_Color(i);
        delay_ms(300);
    }
    RGB_Color(0);
}
