/******************************************************************************
 * 文件名   ：bsp_usart.c
 * 开发板   ：野火 STM32-F103-指南者（STM32F103VET6，72MHz）
 * 库       ：STM32F10x 标准外设库 V3.5.0
 *
 * 功能     ：
 *   K1（PA0）  ：按下 -> RGB 七色灯连续循环；再按一下 -> 熄灭
 *   K2（PC13） ：按下 -> 蜂鸣器常鸣；再按一下 -> 停止
 *   USART1     ：串口接收中断，收到什么就回什么（echo 回显）
 *                另外支持命令：'1' 切换灯  '2' 切换蜂鸣器  'h' 帮助
 *
 * 硬件连接（见野火指南者原理图）：
 *   RGB 灯 ：共阳极接 3.3V，R-PB5、G-PB0、B-PB1，低电平点亮
 *   蜂鸣器 ：PA8 高电平鸣叫（NPN 三极管驱动）
 *   按键   ：K1-PA0、K2-PC13，按下接 3.3V，外部 4.7k 下拉，按下为高电平
 *   串口1  ：PA9-TX、PA10-RX，115200-8-N-1
 *
 * 设计思路：
 *   USART1 接收中断里只做两件事：把收到的字节原样回显（echo），
 *   并记录到 s_rx_flag；命令解析放到主循环做，中断尽量短。
 *   按键用 TIM3 的 1ms 时基做 20ms 采样消抖，全程不阻塞。
 *
 * 注意：USART / TIM / NVIC 全部直接操作寄存器，不依赖
 *       stm32f10x_usart.c，工程漏加该文件也不会报 Undefined symbol。
 *
 * 修改记录：
 *   2026-12-14  新建：串口中断 echo + K1 七色灯 / K2 蜂鸣器
 ******************************************************************************/

#include "bsp_usart.h"

/*============================ 1. 硬件引脚与参数 ============================*/

/* RGB 全彩灯：共阳极，低电平点亮 */
#define RGB_PORT            GPIOB
#define RGB_R_PIN           GPIO_Pin_5
#define RGB_G_PIN           GPIO_Pin_0
#define RGB_B_PIN           GPIO_Pin_1

/* 蜂鸣器：高电平鸣叫 */
#define BEEP_PORT           GPIOA
#define BEEP_PIN            GPIO_Pin_8

/* 独立按键：按下为高电平 */
#define KEY1_PORT           GPIOA
#define KEY1_PIN            GPIO_Pin_0
#define KEY2_PORT           GPIOC
#define KEY2_PIN            GPIO_Pin_13

#define KEY_SCAN_MS         20U         /* 按键采样周期，单位 ms */
#define CMD_GAP_MS          200U        /* 同一串数据的判定间隔，单位 ms */
#define TX_BUF_SIZE         128U        /* 发送环形缓冲区大小 */
#define RGB_STEP_MS         500U        /* 每种颜色停留时间，单位 ms */
#define COLOR_NUM           7           /* 颜色个数：红绿蓝黄青紫白 */

/* USART1：72MHz / (16 x 115200) = 39.0625 -> 尾数 39，小数 1 -> 0x271 */
#define USART1_BRR_115200   0x271U

#define BEEP_ON()           GPIO_SetBits(BEEP_PORT, BEEP_PIN)
#define BEEP_OFF()          GPIO_ResetBits(BEEP_PORT, BEEP_PIN)

/*============================ 2. 七色表 ============================*/

typedef struct
{
    uint8_t r;          /* 1：该路点亮；0：该路熄灭 */
    uint8_t g;
    uint8_t b;
} RGB_Color;

static const RGB_Color g_colors[COLOR_NUM] =
{
    {1, 0, 0},          /* 红 */
    {0, 1, 0},          /* 绿 */
    {0, 0, 1},          /* 蓝 */
    {1, 1, 0},          /* 黄 */
    {0, 1, 1},          /* 青 */
    {1, 0, 1},          /* 紫 */
    {1, 1, 1}           /* 白 */
};

/*============================ 3. 模块内部变量 ============================*/

static volatile uint16_t s_ms = 0;      /* TIM3 累加的 1ms 时基 */

static uint8_t  s_led_run   = 0;        /* 1：七色循环中；0：熄灭 */
static uint8_t  s_led_index = 0;        /* 当前颜色序号 */
static uint16_t s_led_tick  = 0;        /* 上一次换色的时刻 */

static uint8_t  s_beep_on   = 0;        /* 1：蜂鸣器常鸣；0：停止 */

static volatile uint8_t s_rx_byte = 0;  /* 串口收到的字节 */
static volatile uint8_t s_rx_flag = 0;  /* 1：有新字节待处理 */

static uint8_t  s_cmd_lock = 0;        /* 1：同一串数据已响应过，后续字节只回显 */
static uint16_t s_cmd_tick = 0;        /* 上一次收到字节的时刻 */

static uint8_t  s_cmd_byte = 0;         /* 一串数据里的第一个字节 */

static uint8_t  s_tx_buf[TX_BUF_SIZE];  /* 发送环形缓冲区 */
static volatile uint16_t s_tx_head = 0; /* 下一个写入位置 */
static volatile uint16_t s_tx_tail = 0; /* 下一个读出位置 */

/*============================ 4. 底层配置 ============================*/

/* 使能中断：irq 为中断号，prio 越小优先级越高 */
static void NVIC_EnableIRQ_Reg(uint8_t irq, uint8_t prio)
{
    NVIC->IP[irq] = prio;
    NVIC->ISER[irq >> 5] = (uint32_t)1U << (irq & 0x1FU);
}

static void GPIO_Config(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB |
                           RCC_APB2Periph_GPIOC | RCC_APB2Periph_AFIO |
                           RCC_APB2Periph_USART1, ENABLE);

    /* 蜂鸣器 PA8：推挽输出，默认低电平不响 */
    BEEP_OFF();
    gpio.GPIO_Pin   = BEEP_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(BEEP_PORT, &gpio);

    /* 串口 PA9：复用推挽输出；PA10：浮空输入 */
    gpio.GPIO_Pin   = GPIO_Pin_9;
    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin  = GPIO_Pin_10;
    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &gpio);

    /* 按键 K1 PA0、K2 PC13：下拉输入，按下读到高电平 */
    gpio.GPIO_Pin  = KEY1_PIN;
    gpio.GPIO_Mode = GPIO_Mode_IPD;
    GPIO_Init(KEY1_PORT, &gpio);

    gpio.GPIO_Pin  = KEY2_PIN;
    gpio.GPIO_Mode = GPIO_Mode_IPD;
    GPIO_Init(KEY2_PORT, &gpio);

    /* RGB：先输出高电平（熄灭），再切为推挽输出，避免上电闪一下 */
    GPIO_SetBits(RGB_PORT, (uint16_t)(RGB_R_PIN | RGB_G_PIN | RGB_B_PIN));
    gpio.GPIO_Pin   = RGB_R_PIN | RGB_G_PIN | RGB_B_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(RGB_PORT, &gpio);
}

/* TIM3：72MHz / 72 = 1MHz，计数 1000 次 = 1ms，产生更新中断 */
static void TIM3_Config(void)
{
    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;

    TIM3->PSC = 71;
    TIM3->ARR = 999;
    TIM3->CNT = 0;
    TIM3->EGR = TIM_EGR_UG;                 /* 立即装入 PSC/ARR */
    TIM3->SR  = (uint16_t)~TIM_SR_UIF;      /* 清更新标志 */
    TIM3->DIER |= TIM_DIER_UIE;             /* 允许更新中断 */

    NVIC_EnableIRQ_Reg((uint8_t)TIM3_IRQn, 0xC0U);   /* 优先级 3，最低 */

    TIM3->CR1 |= TIM_CR1_CEN;               /* 启动定时器 */
}

/* USART1：115200-8-N-1，开接收中断 */
static void USART1_Config(void)
{
    USART1->BRR = USART1_BRR_115200;
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;

    NVIC_EnableIRQ_Reg((uint8_t)USART1_IRQn, 0x40U); /* 优先级 1，比定时器高 */
}

/*============================ 5. 串口收发 ============================*/

/* 发送一个字节：放进环形缓冲区，由 TXE 中断逐个发走，不阻塞 */
static void USART1_PutChar(uint8_t ch)
{
    uint16_t next = (uint16_t)((s_tx_head + 1U) % TX_BUF_SIZE);

    if (next == s_tx_tail)
    {
        return;                                 /* 缓冲区满，丢弃，避免死等 */
    }

    s_tx_buf[s_tx_head] = ch;
    s_tx_head = next;
    USART1->CR1 |= USART_CR1_TXEIE;             /* 打开发送中断 */
}

/* 发送字符串：只往缓冲区里塞，不再阻塞等待 */
static void USART1_SendString(const char *str)
{
    while (*str != '\0')
    {
        USART1_PutChar((uint8_t)(*str));
        str++;
    }
}

/* 串口中断：RXNE 时回显并记录，TXE 时把缓冲区里的字节逐个发走 */
void USART1_IRQHandler(void)
{
    if (USART1->SR & USART_SR_RXNE)
    {
        uint8_t ch = (uint8_t)(USART1->DR & 0xFFU);   /* 读 DR 同时清 RXNE */

        USART1_PutChar(ch);                           /* 原样回显，实现 echo */

        s_rx_byte = ch;
        s_rx_flag = 1;
    }

    if ((USART1->CR1 & USART_CR1_TXEIE) && (USART1->SR & USART_SR_TXE))
    {
        if (s_tx_tail != s_tx_head)
        {
            USART1->DR = s_tx_buf[s_tx_tail];
            s_tx_tail = (uint16_t)((s_tx_tail + 1U) % TX_BUF_SIZE);
        }
        else
        {
            USART1->CR1 &= (uint16_t)(~USART_CR1_TXEIE);  /* 发完关发送中断 */
        }
    }
}

/* TIM3 中断：1ms 时基 */
void TIM3_IRQHandler(void)
{
    if (TIM3->SR & TIM_SR_UIF)
    {
        TIM3->SR = (uint16_t)~TIM_SR_UIF;
        s_ms++;
    }
}

/*============================ 6. 灯与蜂鸣器 ============================*/

static void RGB_Show(uint8_t index)
{
    const RGB_Color *c = &g_colors[index % COLOR_NUM];
    uint32_t on_mask = 0;

    if (c->r) { on_mask |= RGB_R_PIN; }
    if (c->g) { on_mask |= RGB_G_PIN; }
    if (c->b) { on_mask |= RGB_B_PIN; }

    GPIO_SetBits(RGB_PORT, (uint16_t)(RGB_R_PIN | RGB_G_PIN | RGB_B_PIN));
    GPIO_ResetBits(RGB_PORT, (uint16_t)on_mask);      /* 共阳：低电平点亮 */
}

static void RGB_Off(void)
{
    GPIO_SetBits(RGB_PORT, (uint16_t)(RGB_R_PIN | RGB_G_PIN | RGB_B_PIN));
}

static void Led_Toggle(void)
{
    if (s_led_run)
    {
        s_led_run = 0;
        RGB_Off();
    }
    else
    {
        s_led_run   = 1;
        s_led_index = 0;
        s_led_tick  = s_ms;
        RGB_Show(0);
    }
}

static void Beep_Toggle(void)
{
    if (s_beep_on)
    {
        s_beep_on = 0;
        BEEP_OFF();
    }
    else
    {
        s_beep_on = 1;
        BEEP_ON();
    }
}

static void Led_Process(void)
{
    if (!s_led_run)
    {
        return;
    }

    if ((uint16_t)(s_ms - s_led_tick) >= RGB_STEP_MS)
    {
        s_led_tick  = s_ms;
        s_led_index = (uint8_t)((s_led_index + 1U) % COLOR_NUM);
        RGB_Show(s_led_index);
    }
}

/*============================ 7. 按键扫描 ============================*/

static uint8_t Key_Read(uint8_t index)
{
    if (index == 0U)
    {
        return (GPIO_ReadInputDataBit(KEY1_PORT, KEY1_PIN) == Bit_SET) ? 1U : 0U;
    }

    return (GPIO_ReadInputDataBit(KEY2_PORT, KEY2_PIN) == Bit_SET) ? 1U : 0U;
}

/* 每 20ms 调用一次；连续 2 次（40ms）采样一致才认账，返回 1 表示新按下 */
static uint8_t Key_Scan(uint8_t index)
{
    static uint8_t s_stable[2] = {0, 0};    /* 已确认的稳定状态 */
    static uint8_t s_count[2]  = {0, 0};    /* 连续采样计数 */
    uint8_t raw = Key_Read(index);

    if (raw != s_stable[index])
    {
        s_count[index]++;
        if (s_count[index] >= 2U)
        {
            s_stable[index] = raw;
            s_count[index]  = 0;

            if (raw != 0U)
            {
                return 1U;                  /* 只在按下瞬间返回 1 */
            }
        }
    }
    else
    {
        s_count[index] = 0;
    }

    return 0U;
}

/*============================ 8. 串口命令解析 ============================*/

/* 收到字节先记下来：一串数据里只有第一个字节当命令，其余只回显 */
static void Cmd_Process(void)
{
    if (!s_rx_flag)
    {
        return;
    }

    s_rx_flag = 0;

    if (!s_cmd_lock)
    {
        s_cmd_lock = 1;
        s_cmd_byte = s_rx_byte;         /* 只记住这一串的第一个字节 */
    }

    s_cmd_tick = s_ms;                  /* 每收到一个字节都刷新静默计时 */
}

/* 静默 200ms 之后才执行命令，保证一次发送只响应一次 */
static void Cmd_Execute(void)
{
    uint8_t cmd;

    if (!s_cmd_lock)
    {
        return;
    }

    if ((uint16_t)(s_ms - s_cmd_tick) < CMD_GAP_MS)
    {
        return;
    }

    s_cmd_lock = 0;
    cmd = s_cmd_byte;

    switch (cmd)
    {
    case '1':
        Led_Toggle();
        USART1_SendString(s_led_run ? "\r\nThe character 1 was received, so the RGB LED starts cycling through seven colors.\r\n"
                                    : "\r\nThe character 1 was received, so the RGB LED is turned off.\r\n");
        break;

    case '2':
        Beep_Toggle();
        USART1_SendString(s_beep_on ? "\r\nThe character 2 was received, so the buzzer starts sounding continuously.\r\n"
                                    : "\r\nThe character 2 was received, so the buzzer has stopped.\r\n");
        break;

    case 'h':
    case 'H':
    case '?':
        USART1_SendString("\r\nSend 1 to toggle the LED, send 2 to toggle the buzzer, and any other character is simply echoed back.\r\n");
        break;

    default:
        break;                              /* 其它字符只回显，不处理 */
    }
}

/*============================ 9. 对外接口 ============================*/

void BSP_USART_Init(void)
{
    GPIO_Config();
    TIM3_Config();
    USART1_Config();

    USART1_SendString("\r\nThe USART1 interrupt demo is running now: 115200 baud, 8 data bits, no parity, 1 stop bit, and every character received is sent back unchanged.\r\n");
    USART1_SendString("Press K1 and the RGB LED starts cycling through seven colors, press K1 again and the LED turns off. Press K2 and the buzzer sounds continuously, press K2 again and the buzzer stops.\r\n");
}

void BSP_USART_Loop(void)
{
    static uint16_t s_scan_tick = 0;

    /* 每 20ms 采样一次按键 */
    if ((uint16_t)(s_ms - s_scan_tick) >= KEY_SCAN_MS)
    {
        s_scan_tick = s_ms;

        if (Key_Scan(0U))
        {
            Led_Toggle();
            USART1_SendString(s_led_run ? "\r\nK1 has been pressed, so the RGB LED starts cycling through red, green, blue, yellow, cyan, purple and white.\r\n"
                                        : "\r\nK1 has been pressed again, so the RGB LED is turned off.\r\n");
        }

        if (Key_Scan(1U))
        {
            Beep_Toggle();
            USART1_SendString(s_beep_on ? "\r\nK2 has been pressed, so the buzzer starts sounding continuously.\r\n"
                                        : "\r\nK2 has been pressed again, so the buzzer has stopped.\r\n");
        }
    }

    Led_Process();
    Cmd_Process();
    Cmd_Execute();
}

