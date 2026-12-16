/**
 ******************************************************************************
 * @file    main.c
 * @brief   野火指南者 STM32F103VET6 - DHT11 温湿度采集，串口助手周期显示
 *
 * 硬件连接：
 *   DHT11 DATA -> PE6（板上 4.7k 上拉到 3V3）
 *   USART1     -> PA9(TX) / PA10(RX)，115200-8-N-1
 *
 * 串口助手每 2 秒收到一行：
 *   Temp: 25 C   Hum: 56 %RH
 *   读取失败则提示 DHT11 read error, check wiring
 ******************************************************************************
 */

#include "stm32f10x.h"
#include "bsp_dht11.h"

/* ---------------- USART1 初始化（仅发送） ---------------- */

static void USART1_Init(uint32_t baud)
{
    GPIO_InitTypeDef  GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA |
                           RCC_APB2Periph_USART1 |
                           RCC_APB2Periph_AFIO, ENABLE);

    /* PA9 -> USART1_TX，复用推挽输出 */
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* PA10 -> USART1_RX，浮空输入 */
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    USART_InitStructure.USART_BaudRate            = baud;
    USART_InitStructure.USART_WordLength          = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits            = USART_StopBits_1;
    USART_InitStructure.USART_Parity              = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode               = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &USART_InitStructure);
    USART_Cmd(USART1, ENABLE);
}

static void USART1_SendByte(uint8_t data)
{
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET)
    {
    }
    USART_SendData(USART1, data);
}

static void USART1_SendStr(const char *str)
{
    while (*str != '\0')
    {
        USART1_SendByte((uint8_t)*str++);
    }
}

/** @brief 打印 0~99 的十进制数（DHT11 温湿度均在此范围） */
static void USART1_SendU8(uint8_t n)
{
    if (n >= 10)
    {
        USART1_SendByte((uint8_t)('0' + n / 10));
    }
    USART1_SendByte((uint8_t)('0' + n % 10));
}

/* ---------------- 主函数 ---------------- */

int main(void)
{
    uint8_t humi = 0;
    uint8_t temp = 0;

    USART1_Init(115200);
    DHT11_Init();

    USART1_SendStr("DHT11 Temp/Humidity Monitor\r\n");

    while (1)
    {
        if (DHT11_ReadData(&humi, &temp))
        {
            USART1_SendStr("Temp: ");
            USART1_SendU8(temp);
            USART1_SendStr(" C   Hum: ");
            USART1_SendU8(humi);
            USART1_SendStr(" %RH\r\n");
        }
        else
        {
            USART1_SendStr("DHT11 read error, check wiring\r\n");
        }

        /* 每 2 秒采集一次 */
        DHT11_Delay_ms(2000);
    }
}
