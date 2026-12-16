#ifndef __BSP_DHT11_H
#define __BSP_DHT11_H

#include "stm32f10x.h"

/* DHT11 数据引脚：PE6（原理图 DHT11/DS18B20 接口 U16） */
#define DHT11_PORT      GPIOE
#define DHT11_PIN       GPIO_Pin_6

uint8_t DHT11_Init(void);
uint8_t DHT11_ReadData(uint8_t *humi, uint8_t *temp);
void    DHT11_Delay_us(uint32_t us);
void    DHT11_Delay_ms(uint32_t ms);

#endif
