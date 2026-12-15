/**
 ******************************************************************************
 * @file    main.c
 * @brief   野火「指南者」STM32F103VET6 -- SysTick 精准 500ms + 串口 char 命令控制
 *
 * 硬件连接（依据野火官方原理图/文档）：
 *   RGB 红灯 R  -> PB5   低电平点亮，高电平熄灭
 *   RGB 绿灯 G  -> PB0   低电平点亮，高电平熄灭
 *   RGB 蓝灯 B  -> PB1   低电平点亮，高电平熄灭
 *   蜂鸣器      -> PA8   高电平响，低电平停（注意插上 PA8 蜂鸣器跳帽）
 *   USART1      -> PA9(TX) / PA10(RX)，板载 CH340，波特率 115200
 *
 * 命令（串口助手发送单个字符，char 型）：
 *   '1'  RGB 全亮（白光）      '2'  RGB 全灭
 *   '3'  蜂鸣器响              '4'  蜂鸣器停
 *   其他字符：灯与蜂鸣器都不做任何动作，保持原状态
 *
 * SysTick：配置为 1ms 一次计数，关闭中断，采用查询 COUNTFLAG 的方式
 *          实现精准延时；主循环中的 Delay_500ms() 即为 SysTick 精准 500ms 节拍。
 ******************************************************************************
 */

#include "stm32f10x.h"

/* ---------------- 引脚与电平定义 ---------------- */
#define RGB_R_PORT      GPIOB
#define RGB_R_PIN       GPIO_Pin_5
#define RGB_G_PORT      GPIOB
#define RGB_G_PIN       GPIO_Pin_0
#define RGB_B_PORT      GPIOB
#define RGB_B_PIN       GPIO_Pin_1
#define BUZZER_PORT     GPIOA
#define BUZZER_PIN      GPIO_Pin_8

/* 物理电平（低电平点亮 / 高电平响） */
#define RGB_LEVEL_ON    0
#define RGB_LEVEL_OFF   1
#define BUZZER_LEVEL_ON 1
#define BUZZER_LEVEL_OFF 0

/* 逻辑开关状态（传给控制函数） */
#define RGB_ON          1
#define RGB_OFF         0
#define BUZZER_ON       1
#define BUZZER_OFF      0

#define RGB_ALL_PINS    (RGB_R_PIN | RGB_G_PIN | RGB_B_PIN)

/* ---------------- SysTick 精准时钟 ---------------- */

/**
 * @brief  SysTick 初始化：1ms 一次计数，关闭中断，采用查询方式
 * @note   SystemCoreClock 由 system_stm32f10x.c 提供（本例为 72MHz）
 */
static void SysTick_Init(void)
{
    /* 72MHz / 1000 = 72000 -> 1ms 重载值 */
    SysTick_Config(SystemCoreClock / 1000);
    /* 不使用中断，纯查询 COUNTFLAG，避免与 stm32f10x_it.c 中的
       SysTick_Handler 冲突（无需修改中断文件） */
    SysTick->CTRL &= ~SysTick_CTRL_TICKINT_Msk;
}

/** @brief 基于 SysTick 的精准毫秒延时 */
static void SysTick_Delay_ms(uint32_t ms)
{
    while (ms--)
    {
        /* 计数到 0 时硬件置位 COUNTFLAG，读 CTRL 会自动清标志 */
        while ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) == 0)
        {
        }
    }
}

/** @brief SysTick 精准 500ms 节拍 */
#define Delay_500ms()   SysTick_Delay_ms(500)

/* ---------------- GPIO 初始化 ---------------- */

/** @brief RGB 灯 GPIO 初始化，初始全灭 */
static void RGB_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    GPIO_InitStructure.GPIO_Pin   = RGB_ALL_PINS;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    /* 高电平熄灭 */
    GPIO_SetBits(RGB_R_PORT, RGB_ALL_PINS);
}

/** @brief 蜂鸣器 GPIO 初始化，初始停止 */
static void Buzzer_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    GPIO_InitStructure.GPIO_Pin   = BUZZER_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* 低电平停止 */
    GPIO_ResetBits(BUZZER_PORT, BUZZER_PIN);
}

/* ---------------- USART1 初始化 ---------------- */

static void USART1_Init(uint32_t baud)
{
    GPIO_InitTypeDef  GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA |
                           RCC_APB2Periph_USART1 |
                           RCC_APB2Periph_AFIO, ENABLE);

    /* PA9  -> USART1_TX，复用推挽输出 */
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
    USART_InitStructure.USART_StopBits           = USART_StopBits_1;
    USART_InitStructure.USART_Parity            = USART_Parity_No;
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

/* ---------------- 控制函数 ---------------- */

/** @brief RGB 三色灯统一开/关；如需只亮某一种颜色，把对应引脚单独操作即可 */
static void RGB_Set(uint8_t on)
{
    if (on)
    {
        GPIO_ResetBits(RGB_R_PORT, RGB_ALL_PINS);   /* 低电平点亮 */
    }
    else
    {
        GPIO_SetBits(RGB_R_PORT, RGB_ALL_PINS);     /* 高电平熄灭 */
    }
}

static void Buzzer_Set(uint8_t on)
{
    if (on)
    {
        GPIO_SetBits(BUZZER_PORT, BUZZER_PIN);      /* 高电平响 */
    }
    else
    {
        GPIO_ResetBits(BUZZER_PORT, BUZZER_PIN);    /* 低电平停 */
    }
}

/**
 * @brief 处理 char 型串口命令
 * @param cmd 接收到的字符
 */
static void Command_Process(char cmd)
{
    switch (cmd)
    {
        case '1':
            RGB_Set(RGB_ON);
            USART1_SendStr("RGB ON\r\n");
            break;

        case '2':
            RGB_Set(RGB_OFF);
            USART1_SendStr("RGB OFF\r\n");
            break;

        case '3':
            Buzzer_Set(BUZZER_ON);
            USART1_SendStr("Buzzer ON\r\n");
            break;

        case '4':
            Buzzer_Set(BUZZER_OFF);
            USART1_SendStr("Buzzer OFF\r\n");
            break;

        default:
            /* 其他数字/字符：灯和蜂鸣器都不做反应，保持原状态 */
            break;
    }
}

/* ---------------- 主函数 ---------------- */

int main(void)
{
    RGB_GPIO_Init();
    Buzzer_GPIO_Init();
    USART1_Init(115200);
    SysTick_Init();

    USART1_SendStr("Ready. 1:RGB ON  2:RGB OFF  3:Buzzer ON  4:Buzzer OFF\r\n");

    while (1)
    {
        /* 查询方式接收串口字符（char 型） */
        if (USART_GetFlagStatus(USART1, USART_FLAG_RXNE) != RESET)
        {
            char cmd = (char)USART_ReceiveData(USART1);
            Command_Process(cmd);
        }

        /* SysTick 精准 500ms 时钟节拍 */
        Delay_500ms();
    }
}
