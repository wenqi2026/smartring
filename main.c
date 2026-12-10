/******************************************************************************
 * 文件名 ：main.c
 * 开发板 ：野火 STM32-F103-指南者（STM32F103VET6，72MHz）
 * 库     ：STM32F10x 标准外设库 V3.5.0
 *
 * 功能   ：
 *   K1（PA0）按下 —— 蜂鸣器（PA8）播放一遍 SOS 信号：··· --- ···
 *   K2（PC13）按下 —— RGB 全彩灯（R-PB5，G-PB0，B-PB1）七种颜色循环显示
 *
 * 引脚电平（依据野火指南者原理图）：
 *   蜂鸣器  PA8，输出高电平响，低电平停
 *   RGB 灯  共阳极，对应引脚输出低电平点亮，高电平熄灭
 *   按键    K1-PA0 / K2-PC13，按下为高电平（板上按下接 3.3V，松开经电阻接地）
 *
 * 说明   ：七色灯、蜂鸣器、按键全部写在本文件内，不需要 beep.c / key.c / rgb.c；
 *          用 SysTick 做毫秒计时 + 状态机，播放过程中按键随时能响应，不会卡住。
 ******************************************************************************/

#include "stm32f10x.h"

/*============================ 1. 硬件引脚定义 ============================*/

/* 蜂鸣器：PA8，高电平响 */
#define BEEP_PORT           GPIOA
#define BEEP_PIN            GPIO_Pin_8
#define BEEP_ON()           GPIO_SetBits(BEEP_PORT, BEEP_PIN)
#define BEEP_OFF()          GPIO_ResetBits(BEEP_PORT, BEEP_PIN)

/* 按键：K1-PA0，K2-PC13
   指南者板上的按键回路是“按下接 3.3V、松开经 4.7k 电阻接地”，
   所以按下为高电平。若换成低电平有效的板子，把下面这个宏改成 0 即可。 */
#define KEY_PRESSED_LEVEL   1               /* 1：按下为高；0：按下为低 */
#define KEY_IDLE_LEVEL      (1 - KEY_PRESSED_LEVEL)
#define KEY1_PORT           GPIOA
#define KEY1_PIN            GPIO_Pin_0
#define KEY2_PORT           GPIOC
#define KEY2_PIN            GPIO_Pin_13

/* RGB 全彩灯：共阳极，低电平点亮 */
#define RGB_R_PORT          GPIOB
#define RGB_R_PIN           GPIO_Pin_5
#define RGB_G_PORT          GPIOB
#define RGB_G_PIN           GPIO_Pin_0
#define RGB_B_PORT          GPIOB
#define RGB_B_PIN           GPIO_Pin_1


/*============================ 2. 参数与数据结构 ============================*/

#define MODE_IDLE           0       /* 空闲：灯灭、蜂鸣器停 */
#define MODE_SOS            1       /* 正在播放 SOS */
#define MODE_RGB            2       /* 七色循环显示 */

#define KEY_SCAN_MS         10      /* 按键扫描周期 10ms */
#define RGB_STEP_MS         600     /* 每种颜色显示 600ms */

/* 诊断开关：1 = 上电先“滴”一声，再让红/绿/蓝/白各亮 0.7 秒，用来确认
   新程序有没有烧进去、灯和三个引脚好不好；确认正常后改成 0 即可。 */
#define BOOT_TEST           1

/* 蜂鸣器的一步：响 on_ms，停 off_ms */
typedef struct
{
    uint16_t on_ms;
    uint16_t off_ms;
} BeepStep;

/* RGB 颜色：1 表示该颜色点亮 */
typedef struct
{
    uint8_t r;
    uint8_t g;
    uint8_t b;
} RgbColor;

/* SOS 摩尔斯码：···
 *               ---
 *               ···   单位 150ms，点 150ms，划 450ms */
static const BeepStep g_sos[] =
{
    {150, 150}, {150, 150}, {150, 450},     /* S：三短 */
    {450, 150}, {450, 150}, {450, 450},     /* O：三长 */
    {150, 150}, {150, 150}, {150, 750}      /* S：三短，末尾长停 */
};

#define SOS_STEP_NUM        (sizeof(g_sos) / sizeof(g_sos[0]))

/* 七种颜色：红、绿、蓝、黄、青、紫、白 */
static const RgbColor g_colors[7] =
{
    {1, 0, 0},      /* 红 */
    {0, 1, 0},      /* 绿 */
    {0, 0, 1},      /* 蓝 */
    {1, 1, 0},      /* 黄 */
    {0, 1, 1},      /* 青 */
    {1, 0, 1},      /* 紫 */
    {1, 1, 1}       /* 白 */
};

#define COLOR_NUM           (sizeof(g_colors) / sizeof(g_colors[0]))


/*============================ 3. 全局状态变量 ============================*/

static volatile uint32_t s_ms;          /* 毫秒计数 */
static uint8_t  s_mode;                 /* 当前工作模式 */
static uint8_t  s_sos_index;            /* 当前播放到 SOS 的第几步 */
static uint8_t  s_sos_phase;            /* 1：正在响；0：正在停 */
static uint32_t s_sos_tick;             /* 本步开始的时间戳 */
static uint8_t  s_rgb_index;            /* 当前颜色序号 */
static uint32_t s_rgb_tick;             /* 换色时间戳 */


/*============================ 4. 毫秒时基 ============================*/

/* SysTick 每 1ms 计满一次，这里不开中断，靠查询 COUNTFLAG 累加，
   这样就不用改 stm32f10x_it.c 里的 SysTick_Handler */
static void Time_Init(void)
{
    SysTick->LOAD = SystemCoreClock / 1000U - 1U;
    SysTick->VAL  = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;
}

static uint32_t Millis(void)
{
    if (SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk)   /* 读 CTRL 会自动清标志 */
    {
        s_ms++;
    }
    return s_ms;
}

/* 阻塞延时，只用于按键消抖这类很短的时间 */
void Delay_ms(uint32_t ms)
{
    uint32_t start = Millis();

    while ((Millis() - start) < ms)
    {
    }
}


/*============================ 5. GPIO 初始化 ============================*/

static void Beep_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    GPIO_InitStruct.GPIO_Pin   = BEEP_PIN;
    GPIO_InitStruct.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BEEP_PORT, &GPIO_InitStruct);

    BEEP_OFF();                         /* 上电先不响 */
}

static void Rgb_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    GPIO_InitStruct.GPIO_Pin   = RGB_R_PIN | RGB_G_PIN | RGB_B_PIN;
    GPIO_InitStruct.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* 共阳极：输出高电平全灭 */
    GPIO_SetBits(GPIOB, RGB_R_PIN | RGB_G_PIN | RGB_B_PIN);
}

static void Key_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOC, ENABLE);

    /* K1：PA0。指南者按键按下为高，所以用内部下拉，松开时引脚为低 */
    GPIO_InitStruct.GPIO_Pin   = KEY1_PIN;
    GPIO_InitStruct.GPIO_Mode  = (KEY_PRESSED_LEVEL ? GPIO_Mode_IPD : GPIO_Mode_IPU);
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(KEY1_PORT, &GPIO_InitStruct);

    /* K2：PC13，配置与 K1 相同 */
    GPIO_InitStruct.GPIO_Pin   = KEY2_PIN;
    GPIO_InitStruct.GPIO_Mode  = (KEY_PRESSED_LEVEL ? GPIO_Mode_IPD : GPIO_Mode_IPU);
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(KEY2_PORT, &GPIO_InitStruct);
}


/*============================ 6. RGB 灯控制 ============================*/

/* 显示第 index 种颜色（0~6） */
static void Rgb_Show(uint8_t index)
{
    const RgbColor *color;

    if (index >= COLOR_NUM)
    {
        index = 0;
    }
    color = &g_colors[index];

    /* 低电平点亮，高电平熄灭 */
    GPIO_WriteBit(RGB_R_PORT, RGB_R_PIN, color->r ? Bit_RESET : Bit_SET);
    GPIO_WriteBit(RGB_G_PORT, RGB_G_PIN, color->g ? Bit_RESET : Bit_SET);
    GPIO_WriteBit(RGB_B_PORT, RGB_B_PIN, color->b ? Bit_RESET : Bit_SET);
}

static void Rgb_Off(void)
{
    GPIO_SetBits(GPIOB, RGB_R_PIN | RGB_G_PIN | RGB_B_PIN);
}

/* 开始七色循环 */
static void Rgb_Start(void)
{
    s_mode      = MODE_RGB;
    s_rgb_index = 0;
    s_rgb_tick  = Millis();
    Rgb_Show(s_rgb_index);
}

/* 每 600ms 换一种颜色，7 种循环 */
static void Rgb_Process(void)
{
    if (s_mode != MODE_RGB)
    {
        return;
    }

    if ((Millis() - s_rgb_tick) >= RGB_STEP_MS)
    {
        s_rgb_tick += RGB_STEP_MS;
        s_rgb_index++;
        if (s_rgb_index >= COLOR_NUM)
        {
            s_rgb_index = 0;
        }
        Rgb_Show(s_rgb_index);
    }
}


/*============================ 7. 蜂鸣器 SOS ============================*/

/* 开始播放一遍 SOS */
static void Sos_Start(void)
{
    s_mode      = MODE_SOS;
    s_sos_index = 0;
    s_sos_phase = 1;
    s_sos_tick  = Millis();
    BEEP_ON();
}

/* 非阻塞播放：按表格的时间一步走一步 */
static void Sos_Process(void)
{
    uint32_t elapsed;

    if (s_mode != MODE_SOS)
    {
        return;
    }

    elapsed = Millis() - s_sos_tick;

    if (s_sos_phase)                    /* 响的阶段 */
    {
        if (elapsed >= g_sos[s_sos_index].on_ms)
        {
            BEEP_OFF();
            s_sos_phase = 0;
            s_sos_tick  = Millis();
        }
    }
    else                                /* 停的阶段 */
    {
        if (elapsed >= g_sos[s_sos_index].off_ms)
        {
            s_sos_index++;
            if (s_sos_index >= SOS_STEP_NUM)
            {
                s_mode = MODE_IDLE;     /* 一遍播完，回到空闲 */
                return;
            }
            s_sos_phase = 1;
            s_sos_tick  = Millis();
            BEEP_ON();
        }
    }
}


/*============================ 8. 按键扫描 ============================*/

/* 返回：0 无按键，1 = K1，2 = K2
   每 10ms 调用一次，只在“按下的瞬间”返回一次，按住不会重复触发 */
static uint8_t Key_Scan(void)
{
    static uint8_t last1 = KEY_IDLE_LEVEL;
    static uint8_t last2 = KEY_IDLE_LEVEL;
    uint8_t now1;
    uint8_t now2;
    uint8_t key = 0;

    now1 = GPIO_ReadInputDataBit(KEY1_PORT, KEY1_PIN);
    now2 = GPIO_ReadInputDataBit(KEY2_PORT, KEY2_PIN);

    /* K1 出现“松开 -> 按下”的跳变 */
    if ((last1 != KEY_PRESSED_LEVEL) && (now1 == KEY_PRESSED_LEVEL))
    {
        Delay_ms(20);                   /* 消抖 */
        if (GPIO_ReadInputDataBit(KEY1_PORT, KEY1_PIN) == KEY_PRESSED_LEVEL)
        {
            key = 1;
        }
    }

    /* K2 同上（K1 优先） */
    if ((key == 0) && (last2 != KEY_PRESSED_LEVEL) && (now2 == KEY_PRESSED_LEVEL))
    {
        Delay_ms(20);
        if (GPIO_ReadInputDataBit(KEY2_PORT, KEY2_PIN) == KEY_PRESSED_LEVEL)
        {
            key = 2;
        }
    }

    /* 记录消抖后的电平，按住时不再重复触发 */
    last1 = GPIO_ReadInputDataBit(KEY1_PORT, KEY1_PIN);
    last2 = GPIO_ReadInputDataBit(KEY2_PORT, KEY2_PIN);

    return key;
}


/*============================ 9. 主函数 ============================*/

int main(void)
{
    uint32_t now;
    uint32_t key_tick = 0;
    uint8_t  key;

    Time_Init();            /* 毫秒时基 */
    Beep_Init();
    Rgb_Init();
    Key_Init();

#if BOOT_TEST
    /* 上电自检：先短响一声，再红、绿、蓝、白各亮 0.7 秒 */
    BEEP_ON();
    Delay_ms(80);
    BEEP_OFF();

    Rgb_Show(0);  Delay_ms(700);        /* 红 */
    Rgb_Show(1);  Delay_ms(700);        /* 绿 */
    Rgb_Show(2);  Delay_ms(700);        /* 蓝 */
    Rgb_Show(6);  Delay_ms(700);        /* 白 */
    Rgb_Off();
#endif

    while (1)
    {
        now = Millis();

        /* 每 10ms 扫一次按键 */
        if ((now - key_tick) >= KEY_SCAN_MS)
        {
            key_tick = now;
            key = Key_Scan();

            if (key == 1)                   /* K1：蜂鸣器响 SOS，同时关掉彩灯 */
            {
                Rgb_Off();
                Sos_Start();
            }
            else if (key == 2)              /* K2：七色灯循环，同时关掉蜂鸣器 */
            {
                BEEP_OFF();
#if BOOT_TEST
                BEEP_ON();                  /* 诊断用：K2 被认出来时短响一声 */
                Delay_ms(60);
                BEEP_OFF();
#endif
                Rgb_Start();
            }
        }

        Sos_Process();      /* 蜂鸣器状态机 */
        Rgb_Process();      /* 彩灯状态机 */
    }
}
