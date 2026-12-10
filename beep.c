#include "beep.h"
#include "delay.h"

void BEEP_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    GPIO_InitStruct.GPIO_Pin = GPIO_Pin_8;
    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStruct);
    BEEP_OFF();
}

void BEEP_Play(void)
{
    //三短
    BEEP_ON(); delay_ms(200); BEEP_OFF(); delay_ms(200);
    BEEP_ON(); delay_ms(200); BEEP_OFF(); delay_ms(200);
    BEEP_ON(); delay_ms(200); BEEP_OFF(); delay_ms(300);
    //三长
    BEEP_ON(); delay_ms(600); BEEP_OFF(); delay_ms(200);
    BEEP_ON(); delay_ms(600); BEEP_OFF(); delay_ms(200);
    BEEP_ON(); delay_ms(600); BEEP_OFF(); delay_ms(300);
    //三短
    BEEP_ON(); delay_ms(200); BEEP_OFF(); delay_ms(200);
    BEEP_ON(); delay_ms(200); BEEP_OFF(); delay_ms(200);
    BEEP_ON(); delay_ms(200); BEEP_OFF(); delay_ms(200);
}
