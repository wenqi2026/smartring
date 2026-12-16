/**
 ******************************************************************************
 * @file    main.c
 * @brief   野火指南者 STM32F103VET6 - 串口命令控制 RGB/蜂鸣器 + DHT11 温湿度显示
 *
 * 硬件连接：
 *   RGB  R=PB5  G=PB0  B=PB1   共阳极，低电平点亮
 *   蜂鸣器 PA8                  高电平响
 *   DHT11 DATA -> PE6           板上 4.7k 上拉到 3V3
 *   USART1 -> PA9(TX) / PA10(RX)，115200-8-N-1
 *
 * 串口命令（char 型，单字符）：
 *   '1' RGB 全亮（白光）   '2' RGB 全灭
 *   '3' 蜂鸣器响           '4' 蜂鸣器停
 *   其他字符：灯和蜂鸣器都不动作，保持原状态
 *
 * 温湿度：每 2 秒读一次 DHT11，串口打印温度和湿度；
 *         SysTick 1ms 中断提供精准时基，可派生 500ms 节拍。
 ******************************************************************************
 */

#include "stm32f10x.h"
#include "bsp_dht11.h"

/* ---------------- 引脚定义 ---------------- */
#define RGB_PORT        GPIOB
#define RGB_R_PIN       GPIO_Pin_5
#define RGB_G_PIN       GPIO_Pin_0
#define RGB_B_PIN       GPIO_Pin_1
#define RGB_ALL_PINS    (RGB_R_PIN | RGB_G_PIN | RGB_B_PIN)

#define BEEP_PORT       GPIOA
#define BEEP_PIN        GPIO_Pin_8

/* ---------------- 全局变量（中断与主循环共享） ---------------- */
volatile uint32_t g_tick_ms  = 0;    /* SysTick 1ms 计数 */
volatile char     g_rx_cmd   = 0;    /* 最近收到的命令字符 */
volatile uint8_t  g_rx_flag  = 0;    /* 1 = 有新命令待处理 */

/* ---------------- GPIO 初始化 ---------------- */

static void RGB_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    GPIO_InitStructure.GPIO_Pin   = RGB_ALL_PINS;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(RGB_PORT, &GPIO_InitStructure);
    GPIO_SetBits(RGB_PORT, RGB_ALL_PINS);   /* 高电平熄灭 */
}

static void Buzzer_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    GPIO_InitStructure.GPIO_Pin   = BEEP_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BEEP_PORT, &GPIO_InitStructure);
    GPIO_ResetBits(BEEP_PORT, BEEP_PIN);    /* 低电平停止 */
}

/* ---------------- USART1 初始化（中断接收） ---------------- */

static void USART1_Init(uint32_t baud)
{
    GPIO_InitTypeDef  GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef  NVIC_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA |
                           RCC_APB2Periph_USART1 |
                           RCC_APB2Periph_AFIO, ENABLE);

    /* PA9 -> USART1_TX */
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* PA10 -> USART1_RX */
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

    NVIC_InitStructure.NVIC_IRQChannel                   = USART1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);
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

/** @brief 打印 0~99 的十进制数 */
static void USART1_SendU8(uint8_t n)
{
    if (n >= 10)
    {
        USART1_SendByte((uint8_t)('0' + n / 10));
    }
    USART1_SendByte((uint8_t)('0' + n % 10));
}

/* ---------------- SysTick 1ms 时基 ---------------- */

static void SysTick_Init(void)
{
    /* 72MHz / 1000 = 72000，1ms 进一次中断 */
    SysTick_Config(SystemCoreClock / 1000);
}

/* ---------------- 控制函数 ---------------- */

static void RGB_Set(uint8_t on)
{
    if (on)
    {
        GPIO_ResetBits(RGB_PORT, RGB_ALL_PINS);   /* 低电平点亮 */
    }
    else
    {
        GPIO_SetBits(RGB_PORT, RGB_ALL_PINS);     /* 高电平熄灭 */
    }
}

static void Buzzer_Set(uint8_t on)
{
    if (on)
    {
        GPIO_SetBits(BEEP_PORT, BEEP_PIN);        /* 高电平响 */
    }
    else
    {
        GPIO_ResetBits(BEEP_PORT, BEEP_PIN);      /* 低电平停 */
    }
}

/**
 * @brief 处理 char 型串口命令
 */
static void Command_Process(char cmd)
{
    switch (cmd)
    {
        case '1':
            RGB_Set(1);
            USART1_SendStr("RGB ON\r\n");
            break;

        case '2':
            RGB_Set(0);
            USART1_SendStr("RGB OFF\r\n");
            break;

        case '3':
            Buzzer_Set(1);
            USART1_SendStr("Buzzer ON\r\n");
            break;

        case '4':
            Buzzer_Set(0);
            USART1_SendStr("Buzzer OFF\r\n");
            break;

        default:
            /* 其他数字/字符：灯和蜂鸣器都不做反应，保持原状态 */
            break;
    }
}

/* ---------------- USART1 中断服务函数 ---------------- */

void USART1_IRQHandler(void)
{
    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
    {
        g_rx_cmd  = (char)USART_ReceiveData(USART1);
        g_rx_flag = 1;
    }

    /* 清除溢出错误 ORE：先读 SR 再读 DR */
    if (USART_GetFlagStatus(USART1, USART_FLAG_ORE) != RESET)
    {
        (void)USART1->SR;
        (void)USART1->DR;
    }
}

/* ---------------- 主函数 ---------------- */

int main(void)
{
    uint8_t humi = 0;
    uint8_t temp = 0;
    uint32_t last_sensor = 0;

    RGB_GPIO_Init();
    Buzzer_GPIO_Init();
    USART1_Init(115200);
    DHT11_Init();
    SysTick_Init();

    USART1_SendStr("Ready. 1:RGB ON  2:RGB OFF  3:Buzzer ON  4:Buzzer OFF\r\n");

    while (1)
    {
        /* 1. 处理串口命令 */
        if (g_rx_flag)
        {
            g_rx_flag = 0;
            Command_Process(g_rx_cmd);
        }

        /* 2. 每 2 秒读一次 DHT11 并打印温湿度 */
        if (g_tick_ms - last_sensor >= 2000U)
        {
            last_sensor = g_tick_ms;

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
        }
    }
}
