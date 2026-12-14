/******************************************************************************
 * 文件名   ：bsp_exti.c
 * 开发板   ：野火 STM32-F103-指南者（STM32F103VET6，72MHz）
 * 库       ：STM32F10x 标准外设库 V3.5.0
 *
 * 功能     ：
 *   K1（PA0 ，EXTI0 ，上升沿）-> RGB 全彩灯七色循环；再按一次熄灭
 *   K2（PC13，EXTI13，上升沿）-> 蜂鸣器三短三长三短（SOS）；再按一次停止
 *
 * 硬件连接（依据野火指南者原理图）：
 *   RGB 灯 ：共阳极接 3.3V，R-PB5、G-PB0、B-PB1，低电平点亮
 *   蜂鸣器 ：PA8 高电平鸣叫（NPN 三极管驱动）
 *   按键   ：K1-PA0、K2-PC13，按下接 3.3V（板载 4.7k 下拉），按下为高电平
 *
 * 设计思路：
 *   两个按键都走 EXTI 外部中断，中断里只做“消抖 + 置事件标志”，
 *   主循环根据事件标志切换状态、刷新灯色，全程不用 delay 死等，
 *   所以按 K2 时 K1 的灯色循环不会卡顿。
 *
 *   注意     ：EXTI 直接配置寄存器，不依赖 stm32f10x_exti.c，
 *            避免工程漏加该文件时出现 Undefined symbol 链接错误。
 *
 * 修改记录：
 *   2026-12-14  新建，中断版 K1 控灯 / K2 控蜂鸣器
 ******************************************************************************/

#include "bsp_exti.h"

/*============================ 1. 引脚与参数定义 ============================*/

/* RGB 全彩灯（共阳极，低电平点亮） */
#define RGB_PORT            GPIOB
#define RGB_R_PIN           GPIO_Pin_5
#define RGB_G_PIN           GPIO_Pin_0
#define RGB_B_PIN           GPIO_Pin_1

/* 蜂鸣器（高电平鸣叫） */
#define BEEP_PORT           GPIOA
#define BEEP_PIN            GPIO_Pin_8

/* 按键（按下为高电平，松开为低电平） */
#define KEY1_PORT           GPIOA
#define KEY1_PIN            GPIO_Pin_0
#define KEY2_PORT           GPIOC
#define KEY2_PIN            GPIO_Pin_13

#define KEY_DEBOUNCE_MS     20U         /* 按键消抖时间，单位 ms */
#define RGB_STEP_MS         500U        /* 每种颜色停留时间，单位 ms */
#define COLOR_NUM           7           /* 七色：红绿蓝黄青紫白 */

#define BEEP_ON()           GPIO_SetBits(BEEP_PORT, BEEP_PIN)
#define BEEP_OFF()          GPIO_ResetBits(BEEP_PORT, BEEP_PIN)

/*============================ 2. 颜色表 ============================*/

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

/*============================ 2.1 蜂鸣器节奏表 ============================*/

#define SOS_STEP_NUM        9

typedef struct
{
    uint16_t on_ms;             /* 鸣叫时间 */
    uint16_t off_ms;            /* 停止时间 */
} BEEP_STEP;

/* 三短(150ms) -> 三长(500ms) -> 三短(150ms)，一轮结束停 800ms 再循环 */
static const BEEP_STEP g_sos[SOS_STEP_NUM] =
{
    {150, 150}, {150, 150}, {150, 450},     /* 短 短 短 */
    {500, 200}, {500, 200}, {500, 450},     /* 长 长 长 */
    {150, 150}, {150, 150}, {150, 800}      /* 短 短 短 */
};

/*============================ 3. 全局状态 ============================*/

static volatile uint32_t s_ms = 0U;             /* 系统运行毫秒数 */
static volatile uint32_t s_key1_tick = 0U;      /* K1 上次有效中断时刻 */
static volatile uint32_t s_key2_tick = 0U;      /* K2 上次有效中断时刻 */
static volatile uint8_t  s_key1_event = 0U;     /* K1 按下事件标志 */
static volatile uint8_t  s_key2_event = 0U;     /* K2 按下事件标志 */

static uint8_t  s_led_run = 0U;                  /* 0：灯灭；1：七色循环 */
static uint8_t  s_color_index = 0U;             /* 当前颜色序号 */
static uint32_t s_color_tick = 0U;              /* 上次换色时刻 */
static uint8_t  s_beep_run = 0U;                  /* 0：停止；1：SOS 循环 */
static uint8_t  s_beep_step = 0U;                 /* 当前第几个节奏 */
static uint8_t  s_beep_phase = 0U;                /* 1：鸣叫；0：间隔 */
static uint32_t s_beep_tick = 0U;                 /* 当前阶段开始时刻 */

/*============================ 4. 内部函数声明 ============================*/

static void Time_Init(void);
static void RGB_Init(void);
static void RGB_AllOff(void);
static void RGB_Show(uint8_t index);
static void BEEP_Init(void);
static void Key_EXTI_Init(void);
static void Beep_Process(void);

/*============================ 5. 系统时基 ============================*/

/* TIM2 每 1ms 中断一次，给按键消抖和 RGB 换色提供时基。
   直接用寄存器配置，不依赖 stm32f10x_tim.c 和 stm32f10x_it.c。 */
void TIM2_IRQHandler(void)
{
    if ((TIM2->SR & TIM_SR_UIF) != 0U)
    {
        TIM2->SR = ~TIM_SR_UIF;         /* 写 1 清更新中断标志 */
        s_ms++;
    }
}

static void Time_Init(void)
{
    NVIC_InitTypeDef NVIC_InitStructure;

    /* TIM2 时钟 72MHz：72 分频后 1MHz，计 1000 次正好 1ms */
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;

    TIM2->PSC = 72U - 1U;
    TIM2->ARR = 1000U - 1U;
    TIM2->CNT = 0U;
    TIM2->EGR = TIM_EGR_UG;             /* 立即装载分频和重装值 */
    TIM2->SR  = 0U;                      /* 清更新标志 */
    TIM2->DIER |= TIM_DIER_UIE;          /* 允许更新中断 */
    TIM2->CR1 |= TIM_CR1_CEN;            /* 启动 TIM2 */

    NVIC_InitStructure.NVIC_IRQChannel = TIM2_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
}

/*============================ 6. GPIO 初始化 ============================*/

static void RGB_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = RGB_R_PIN | RGB_G_PIN | RGB_B_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(RGB_PORT, &GPIO_InitStructure);

    RGB_AllOff();                       /* 上电默认全灭 */
}

static void BEEP_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = BEEP_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BEEP_PORT, &GPIO_InitStructure);

    BEEP_OFF();                         /* 上电默认不响 */
}

/*============================ 7. 按键外部中断初始化 ============================*/

static void Key_EXTI_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    /* 外部中断要用 AFIO，必须同时打开 GPIOA、GPIOC、AFIO 时钟 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOC |
                           RCC_APB2Periph_AFIO, ENABLE);

    /* K1：PA0，下拉输入（板载 4.7k 下拉，按下为高电平） */
    GPIO_InitStructure.GPIO_Pin   = KEY1_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_IPD;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(KEY1_PORT, &GPIO_InitStructure);

    /* K2：PC13，下拉输入 */
    GPIO_InitStructure.GPIO_Pin   = KEY2_PIN;
    GPIO_Init(KEY2_PORT, &GPIO_InitStructure);

    /* 把 PA0 映射到 EXTI0，把 PC13 映射到 EXTI13。
       这里直接写 AFIO 寄存器，不调用 stm32f10x_exti.c 的库函数，
       工程即使漏加该文件也不会出现 Undefined symbol。 */
    AFIO->EXTICR[0] = (AFIO->EXTICR[0] & ~0x000FUL) | 0x0000UL;   /* PA0  -> EXTI0  */
    AFIO->EXTICR[3] = (AFIO->EXTICR[3] & ~0x00F0UL) | 0x0020UL;   /* PC13 -> EXTI13 */

    /* EXTI0、EXTI13：中断模式，只开上升沿 */
    EXTI->IMR  |= (EXTI_Line0 | EXTI_Line13);
    EXTI->EMR  &= ~(EXTI_Line0 | EXTI_Line13);
    EXTI->RTSR |= (EXTI_Line0 | EXTI_Line13);
    EXTI->FTSR &= ~(EXTI_Line0 | EXTI_Line13);
    EXTI->PR    = (EXTI_Line0 | EXTI_Line13);    /* 写 1 清除可能残留的挂起位 */

    /* NVIC：EXTI0 中断 */
    NVIC_InitStructure.NVIC_IRQChannel                   = EXTI0_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    /* NVIC：EXTI13 属于 EXTI15_10 中断组 */
    NVIC_InitStructure.NVIC_IRQChannel                   = EXTI15_10_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 2;
    NVIC_Init(&NVIC_InitStructure);
}

/*============================ 8. 中断服务函数 ============================*/

/* K1：PA0 -> EXTI0 */
void EXTI0_IRQHandler(void)
{
    if ((EXTI->PR & EXTI_Line0) != 0U)
    {
        EXTI->PR = EXTI_Line0;                  /* 写 1 清标志，防止重复进中断 */

        /* 20ms 消抖：抖动产生的后续上升沿直接丢弃 */
        if ((uint32_t)(s_ms - s_key1_tick) >= KEY_DEBOUNCE_MS)
        {
            s_key1_tick  = s_ms;
            s_key1_event = 1U;
        }
    }
}

/* K2：PC13 -> EXTI13（和 EXTI10~15 共用一个中断入口） */
void EXTI15_10_IRQHandler(void)
{
    if ((EXTI->PR & EXTI_Line13) != 0U)
    {
        EXTI->PR = EXTI_Line13;

        if ((uint32_t)(s_ms - s_key2_tick) >= KEY_DEBOUNCE_MS)
        {
            s_key2_tick  = s_ms;
            s_key2_event = 1U;
        }
    }
}

/*============================ 9. RGB 灯控制 ============================*/

static void RGB_AllOff(void)
{
    /* 共阳极：三路都输出高电平，灯灭 */
    GPIO_SetBits(RGB_PORT, RGB_R_PIN | RGB_G_PIN | RGB_B_PIN);
}

static void RGB_Show(uint8_t index)
{
    const RGB_Color *color;

    if (index >= COLOR_NUM)
    {
        index = 0U;
    }
    color = &g_colors[index];

    /* 共阳极：需要亮的颜色输出低电平，不需要的输出高电平 */
    if (color->r != 0U)
    {
        GPIO_ResetBits(RGB_PORT, RGB_R_PIN);
    }
    else
    {
        GPIO_SetBits(RGB_PORT, RGB_R_PIN);
    }

    if (color->g != 0U)
    {
        GPIO_ResetBits(RGB_PORT, RGB_G_PIN);
    }
    else
    {
        GPIO_SetBits(RGB_PORT, RGB_G_PIN);
    }

    if (color->b != 0U)
    {
        GPIO_ResetBits(RGB_PORT, RGB_B_PIN);
    }
    else
    {
        GPIO_SetBits(RGB_PORT, RGB_B_PIN);
    }
}

/*============================ 9.1 蜂鸣器节奏 ============================*/

/* 非阻塞播放三短三长三短，主循环每圈调用一次 */
static void Beep_Process(void)
{
    uint32_t elapsed;

    if (s_beep_run == 0U)
    {
        return;
    }

    elapsed = (uint32_t)(s_ms - s_beep_tick);

    if (s_beep_phase != 0U)             /* 鸣叫阶段 */
    {
        if (elapsed >= (uint32_t)g_sos[s_beep_step].on_ms)
        {
            BEEP_OFF();
            s_beep_phase = 0U;
            s_beep_tick  = s_ms;
        }
    }
    else                                /* 间隔阶段 */
    {
        if (elapsed >= (uint32_t)g_sos[s_beep_step].off_ms)
        {
            s_beep_step++;
            if (s_beep_step >= SOS_STEP_NUM)
            {
                s_beep_step = 0U;       /* 一轮结束，从头再来 */
            }
            s_beep_phase = 1U;
            s_beep_tick  = s_ms;
            BEEP_ON();
        }
    }
}

/*============================ 10. 对外接口 ============================*/

void BSP_Init(void)
{
    Time_Init();            /* 1ms 系统时基 */
    RGB_Init();             /* RGB 灯，默认全灭 */
    BEEP_Init();            /* 蜂鸣器，默认不响 */
    Key_EXTI_Init();        /* K1/K2 外部中断 */
}

void BSP_Loop(void)
{
    /* ---------- K1：七色灯开 / 关 ---------- */
    if (s_key1_event != 0U)
    {
        s_key1_event = 0U;
        s_led_run = (uint8_t)(s_led_run ? 0U : 1U);

        if (s_led_run != 0U)
        {
            s_color_index = 0U;
            s_color_tick  = s_ms;
            RGB_Show(s_color_index);        /* 先亮红色 */
        }
        else
        {
            RGB_AllOff();                   /* 再按一次，灯灭 */
        }
    }

    /* ---------- K2：三短三长三短（SOS）开 / 关 ---------- */
    if (s_key2_event != 0U)
    {
        s_key2_event = 0U;

        if (s_beep_run != 0U)
        {
            s_beep_run = 0U;                /* 再按一次：立即停 */
            BEEP_OFF();
        }
        else
        {
            s_beep_run   = 1U;              /* 按一下：从第一声短鸣开始 */
            s_beep_step  = 0U;
            s_beep_phase = 1U;
            s_beep_tick  = s_ms;
            BEEP_ON();
        }
    }

    /* ---------- 灯亮时每 500ms 换一种颜色，七色循环 ---------- */
    if ((s_led_run != 0U) &&
        ((uint32_t)(s_ms - s_color_tick) >= RGB_STEP_MS))
    {
        s_color_tick += RGB_STEP_MS;        /* 累加，避免长跑累积误差 */

        s_color_index++;
        if (s_color_index >= COLOR_NUM)
        {
            s_color_index = 0U;
        }
        RGB_Show(s_color_index);
    }

    Beep_Process();         /* 蜂鸣器三短三长三短节奏 */
}
