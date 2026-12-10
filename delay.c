#include "delay.h"

void delay_ms(uint32_t ms)
{
	uint32_t i,j;
	for(i = ms; i > 0; i--)
		for(j = 7200; j > 0; j--);
}
