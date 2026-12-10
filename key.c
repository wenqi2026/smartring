#include "key.h"
#include "delay.h"

void KEY_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    GPIO_InitStruct.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1;
    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_IPU; //…œ¿≠ ‰»Î
    GPIO_Init(GPIOA, &GPIO_InitStruct);
}

uint8_t KEY_Scan(void)
{
    if(GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_0) == 0)
    {
        delay_ms(20);
        if(GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_0) == 0)
        {
            while(GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_0) == 0);
            return 1;
        }
    }
    if(GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_1) == 0)
    {
        delay_ms(20);
        if(GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_1) == 0)
        {
            while(GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_1) == 0);
            return 2;
        }
    }
    return 0;
}
