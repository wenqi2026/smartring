/**
 ******************************************************************************
 * @file    main.c
 * @brief   STM32F103VET6 (72MHz) + STemWin + FreeRTOS
 *
 *  UI:
 *    Page 0 (default): blue About page
 *                      school = 内蒙古民族大学, 学号 249051191056, 姓名 温淇
 *    Page 1           : blue sensor page
 *                      temperature / humidity / MPU6050 step count
 *
 *  Keys:
 *    K1 short press : buzzer ON/OFF toggle
 *    K1 long press  : switch page (about <-> sensor)
 *    K2 press       : RGB 7-color light ON/OFF toggle
 *
 *  Hardware:
 *    RGB LED   PB5(R) / PB0(G) / PB1(B)  active LOW (common anode)
 *    Buzzer    PA8  active HIGH
 *    K1        PA0  active HIGH (pressed=1, external 4.7k pull-down)
 *    K2        PC13 active HIGH (pressed=1, external 4.7k pull-down)
 *    DHT11     PE6
 *    MPU6050   soft I2C: PB6 SCL, PB7 SDA
 *    LCD BL    PD12 active LOW
 *    USART1    PA9/PA10 115200-8-N-1
 ******************************************************************************
 */

#ifndef APP_VERSION
#define APP_VERSION  3
#endif

#include "stm32f10x.h"
#include "FreeRTOS.h"
#include "task.h"
#include "GUI.h"
#include "bsp_dht11.h"
#include "bsp_mpu6050.h"
#include "bsp_ili9341_lcd_emwin.h"
#include "bsp_font_cn.h"
#include <stdio.h>
#include <string.h>

/* ------------------------- hardware definitions ------------------------- */
#define RGB_PORT        GPIOB
#define RGB_R_PIN       GPIO_Pin_5
#define RGB_G_PIN       GPIO_Pin_0
#define RGB_B_PIN       GPIO_Pin_1
#define RGB_ALL_PINS    (RGB_R_PIN | RGB_G_PIN | RGB_B_PIN)

#define BEEP_PORT       GPIOA
#define BEEP_PIN        GPIO_Pin_8

#define KEY_PORT        GPIOA
#define KEY_PIN         GPIO_Pin_0
#define KEY2_PORT       GPIOC
#define KEY2_PIN        GPIO_Pin_13

/* ------------------------- task handles ------------------------- */
static TaskHandle_t hCmdRx;
static TaskHandle_t hKey;
static TaskHandle_t hRGB;
static TaskHandle_t hBeep;
static TaskHandle_t hGUI;
static TaskHandle_t hDHT;
static TaskHandle_t hMPU;
static TaskHandle_t hHeart;

/* ------------------------- shared state ------------------------- */
volatile uint8_t g_rgb_blink = 0;   /* 1 = RGB 7-color blinking */
volatile uint8_t g_beep_on   = 0;   /* 1 = buzzer on */
volatile uint8_t g_page_event = 0;  /* set by long-press K1 */
volatile uint8_t g_ui_mode = 0;     /* 0 = About info page, 1 = sensor page */
volatile uint8_t g_temp = 0;
volatile uint8_t g_humi = 0;
volatile uint8_t g_dht_ok = 0;
volatile char    g_rx_cmd = 0;
volatile uint8_t g_rx_flag = 0;

volatile uint8_t  g_mpu_ok = 0;
volatile int16_t  g_acc_x = 0, g_acc_y = 0, g_acc_z = 0;
volatile uint32_t g_step_count = 0;

/* ------------------------- sensor page layout ------------------------- */
#define CARD_TEMP_X   10
#define CARD_TEMP_Y   46
#define CARD_TEMP_W   104
#define CARD_TEMP_H   116
#define CARD_HUMI_X   126
#define CARD_HUMI_Y   46
#define CARD_HUMI_W   104
#define CARD_HUMI_H   116
#define CARD_STEP_X   10
#define CARD_STEP_Y   176
#define CARD_STEP_W   220
#define CARD_STEP_H   112

/* ========================= GPIO init ========================= */

static void RGB_GPIO_Init(void)
{
    GPIO_InitTypeDef gpio;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    gpio.GPIO_Pin   = RGB_ALL_PINS;
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(RGB_PORT, &gpio);
    GPIO_SetBits(RGB_PORT, RGB_ALL_PINS);          /* all off (active low) */
}

static void Buzzer_GPIO_Init(void)
{
    GPIO_InitTypeDef gpio;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    gpio.GPIO_Pin   = BEEP_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BEEP_PORT, &gpio);
    GPIO_ResetBits(BEEP_PORT, BEEP_PIN);           /* buzzer off */
}

static void Buzzer_Set(uint8_t on)
{
    if (on) GPIO_SetBits(BEEP_PORT, BEEP_PIN);
    else    GPIO_ResetBits(BEEP_PORT, BEEP_PIN);
}

static void Key_GPIO_Init(void)
{
    GPIO_InitTypeDef gpio;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOC, ENABLE);
    gpio.GPIO_Pin  = KEY_PIN;
    gpio.GPIO_Mode = GPIO_Mode_IPD;   /* K1 按下接高，内部下拉 */
    GPIO_Init(KEY_PORT, &gpio);
    gpio.GPIO_Pin  = KEY2_PIN;
    gpio.GPIO_Mode = GPIO_Mode_IPD;   /* K2 按下接高，内部下拉（官方原理图 4.7k 下拉） */
    GPIO_Init(KEY2_PORT, &gpio);
}

/* ========================= USART1 ========================= */

static void USART1_Init(uint32_t baud)
{
    GPIO_InitTypeDef  gpio;
    USART_InitTypeDef usart;
    NVIC_InitTypeDef  nvic;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA |
                           RCC_APB2Periph_USART1 |
                           RCC_APB2Periph_AFIO, ENABLE);

    gpio.GPIO_Pin   = GPIO_Pin_9;
    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin  = GPIO_Pin_10;
    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &gpio);

    usart.USART_BaudRate            = baud;
    usart.USART_WordLength          = USART_WordLength_8b;
    usart.USART_StopBits            = USART_StopBits_1;
    usart.USART_Parity              = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &usart);

    nvic.NVIC_IRQChannel                   = USART1_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 1;
    nvic.NVIC_IRQChannelSubPriority        = 0;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);
    USART_Cmd(USART1, ENABLE);
}

static void USART1_SendByte(uint8_t data)
{
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET) {}
    USART_SendData(USART1, data);
}

static void USART1_SendStr(const char *str)
{
    while (*str != '\0') USART1_SendByte((uint8_t)*str++);
}

static void USART1_SendU8(uint8_t n)
{
    if (n >= 10) USART1_SendByte((uint8_t)('0' + n / 10));
    USART1_SendByte((uint8_t)('0' + n % 10));
}

static void USART1_SendInt(int32_t n)
{
    char tmp[12];
    uint8_t i = 0;
    uint32_t v;
    if (n < 0)
    {
        USART1_SendByte('-');
        v = (uint32_t)(-n);
    }
    else
    {
        v = (uint32_t)n;
    }
    if (v == 0)
    {
        USART1_SendByte('0');
        return;
    }
    while (v > 0 && i < sizeof(tmp))
    {
        tmp[i++] = (char)('0' + (v % 10U));
        v /= 10U;
    }
    while (i > 0)
    {
        USART1_SendByte((uint8_t)tmp[--i]);
    }
}

/* ========================= RGB 7-color helper ========================= */
/* Common-anode RGB: a bit set in on_mask drives that pin LOW (LED on). */
static const uint16_t rgb_color_mask[8] = {
    0,                                        /* 0 off   */
    RGB_R_PIN,                                /* 1 red   */
    RGB_G_PIN,                                /* 2 green */
    RGB_R_PIN | RGB_G_PIN,                    /* 3 yellow*/
    RGB_B_PIN,                                /* 4 blue  */
    RGB_R_PIN | RGB_B_PIN,                    /* 5 magenta */
    RGB_G_PIN | RGB_B_PIN,                    /* 6 cyan  */
    RGB_R_PIN | RGB_G_PIN | RGB_B_PIN         /* 7 white */
};

static void RGB_SetColor(uint8_t idx)
{
    uint16_t on_mask = rgb_color_mask[idx & 7U];
    GPIO_SetBits(RGB_PORT, RGB_ALL_PINS);
    GPIO_ResetBits(RGB_PORT, on_mask);
}

/* ========================= Task: USART commands ========================= */
static void Task_CmdRx(void *arg)
{
    (void)arg;
    for (;;)
    {
        if (g_rx_flag)
        {
            g_rx_flag = 0;
            switch (g_rx_cmd)
            {
                case '1': g_rgb_blink = 1; USART1_SendStr("RGB blink ON\r\n");  break;
                case '2': g_rgb_blink = 0; USART1_SendStr("RGB blink OFF\r\n"); break;
                case '3': g_beep_on   = 1; Buzzer_Set(1); USART1_SendStr("Buzzer ON\r\n");     break;
                case '4': g_beep_on   = 0; Buzzer_Set(0); USART1_SendStr("Buzzer OFF\r\n");    break;
                default: break;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

/* ========================= Task: K1 / K2 ========================= */
/* K1 short = buzzer toggle, K1 long (>=1000ms) = page switch,
   K2 = RGB 7-color blinking ON/OFF. */
static void Task_Key(void *arg)
{
    uint8_t  k1_idle, k2_idle;
    uint8_t  k1_active, k2_active;
    uint8_t  k1_stable, k2_stable;
    uint8_t  k1_deb = 0, k2_deb = 0;
    uint8_t  k1_long_sent = 0;
    uint8_t  raw;
    TickType_t k1_down_tick = 0;
    (void)arg;

    /* K1/K2: 官方原理图均为 4.7k 下拉，空闲 0、按下 1 */
    vTaskDelay(pdMS_TO_TICKS(80));
    k1_idle = 0;
    k2_idle = 0;
    k1_active = 1;
    k2_active = 1;
    k1_stable = k1_idle;
    k2_stable = k2_idle;
    USART1_SendStr("Key idle K1=");
    USART1_SendInt((int32_t)GPIO_ReadInputDataBit(KEY_PORT, KEY_PIN));
    USART1_SendStr(" K2=");
    USART1_SendInt((int32_t)GPIO_ReadInputDataBit(KEY2_PORT, KEY2_PIN));
    USART1_SendStr("\r\n");

    for (;;)
    {
        /* ---- K1: debounce + short/long detection ---- */
        raw = (uint8_t)GPIO_ReadInputDataBit(KEY_PORT, KEY_PIN);
        if (raw != k1_stable)
        {
            if (++k1_deb >= 2)
            {
                k1_deb = 0;
                k1_stable = raw;
                if (raw == k1_active)           /* pressed */
                {
                    k1_down_tick = xTaskGetTickCount();
                    k1_long_sent = 0;
                }
                else                            /* released */
                {
                    if (!k1_long_sent)          /* short press */
                    {
                        g_beep_on = !g_beep_on;
                        Buzzer_Set(g_beep_on);
                        USART1_SendStr(g_beep_on ? "K1: Buzzer ON\r\n" : "K1: Buzzer OFF\r\n");
                    }
                }
            }
        }
        else
        {
            k1_deb = 0;
        }

        if (k1_stable == k1_active && !k1_long_sent &&
            (xTaskGetTickCount() - k1_down_tick) >= pdMS_TO_TICKS(1000))
        {
            k1_long_sent = 1;
            g_page_event = 1;
            USART1_SendStr("K1 long: page switch\r\n");
        }

        /* ---- K2: debounce, toggle RGB light ---- */
        raw = (uint8_t)GPIO_ReadInputDataBit(KEY2_PORT, KEY2_PIN);
        if (raw != k2_stable)
        {
            if (++k2_deb >= 2)
            {
                k2_deb = 0;
                k2_stable = raw;
                if (raw == k2_active)           /* pressed */
                {
                    g_rgb_blink = !g_rgb_blink;
                    USART1_SendStr(g_rgb_blink ? "K2: RGB light ON\r\n" : "K2: RGB light OFF\r\n");
                }
            }
        }
        else
        {
            k2_deb = 0;
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

/* ========================= Task: RGB refresh ========================= */
static void Task_RGB(void *arg)
{
    (void)arg;
    for (;;)
    {
        if (g_rgb_blink)
        {
            RGB_SetColor(7);               /* K2 打开：RGB 白色常亮 */
        }
        else
        {
            RGB_SetColor(0);               /* K2 关闭：全灭 */
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

/* ========================= Task: buzzer refresh ========================= */
static void Task_Beep(void *arg)
{
    (void)arg;
    for (;;)
    {
        Buzzer_Set(g_beep_on);
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

/* ---------------------- MPU6050 helpers ---------------------- */
static int32_t accel_mg(int16_t raw) { return (int32_t)raw * 1000 / 16384; }

static uint32_t isqrt32(uint32_t n)
{
    uint32_t x = n, y;
    if (n == 0) return 0;
    y = (x + 1) / 2;
    while (y < x) { x = y; y = (x + n / x) / 2; }
    return x;
}

/* ========================= Task: STemWin display ========================= */
static void Task_GUI(void *arg)
{
    char buf[32];
    uint32_t loops = 0;
    static uint8_t frame_drawn = 0;
    static uint8_t last_mode = 0xFF;
    static char s_temp[8] = {0};
    static char s_humi[8] = {0};
    static char s_step[16] = {0};
    static char s_ok[12] = {0};
    (void)arg;

    USART1_SendStr("GUI: init start\r\n");
    /* STemWin GUI_Init runs an internal CRC self-test; the CRC clock must
       be enabled first, otherwise it reads back 0 and loops forever. */
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_CRC, ENABLE);
    GUI_Init();
    {
        uint8_t mad_before = ILI9341_ReadReg(0x36);
        uint8_t mad_after;
        ILI9341_WriteReg(0x36, 0x40);   /* re-apply after STemWin init: MX=1, BGR=0 */
        mad_after = ILI9341_ReadReg(0x36);
        USART1_SendStr("MADCTL before=");
        USART1_SendInt((int32_t)mad_before);
        USART1_SendStr(" after=");
        USART1_SendInt((int32_t)mad_after);
        USART1_SendStr("\r\n");
    }
    GUI_SetTextMode(GUI_TM_TRANS);
    USART1_SendStr("GUI: init ok\r\n");

    for (;;)
    {
        if (g_page_event)
        {
            g_page_event = 0;
            g_ui_mode ^= 1;                 /* 0 <-> 1, two pages */
            USART1_SendStr(g_ui_mode ? "PAGE 2: sensor\r\n" : "PAGE 1: about\r\n");
        }

        /* Only clear the screen when the page changes (no periodic full redraw) */
        if (g_ui_mode != last_mode)
        {
            GUI_SetBkColor(GUI_BLUE);
            GUI_Clear();
            frame_drawn = 0;
            last_mode = g_ui_mode;
            s_temp[0] = 0; s_humi[0] = 0; s_step[0] = 0; s_ok[0] = 0;
        }

        /* ---- static part: drawn only once per page ---- */
        if (!frame_drawn)
        {
            GUI_SetTextMode(GUI_TM_TRANS);

            if (g_ui_mode == 0)
            {
                /* ===== About info page (blue, reference style) ===== */
                static const unsigned char school[]   = {CN24_IN, CN24_MENG, CN24_GU, CN24_MIN,
                                                         CN24_ZU, CN24_DA, CN24_XUE};
                static const unsigned char xuehao[]   = {CN24_XUE, CN24_HAO};
                static const unsigned char xingming[] = {CN24_XING, CN24_MING};
                static const unsigned char name[]     = {CN24_WEN, CN24_QI};
                int num_w, total_w, x0;

                GUI_SetColor(GUI_WHITE);
                GUI_SetFont(GUI_FONT_16_1);
                GUI_DispStringAt("About", 12, 10);

                /* 校名：内蒙古民族大学 */
                CN24_DrawLine(29, 44, school, 7);

                /* 学号 249051191056 */
                GUI_SetFont(GUI_FONT_24B_1);
                num_w = GUI_GetStringDistX("249051191056");
                total_w = 50 + 8 + num_w;
                x0 = (240 - total_w) / 2;
                GUI_SetColor(GUI_CYAN);
                CN24_DrawLine(x0, 108, xuehao, 2);
                GUI_SetColor(GUI_WHITE);
                GUI_DispStringAt("249051191056", x0 + 58, 108);

                /* 姓名 温淇 */
                x0 = (240 - (50 + 8 + 50)) / 2;
                GUI_SetColor(GUI_CYAN);
                CN24_DrawLine(x0, 172, xingming, 2);
                GUI_SetColor(GUI_WHITE);
                CN24_DrawLine(x0 + 58, 172, name, 2);

                GUI_SetFont(GUI_FONT_16_1);
                GUI_SetColor(GUI_WHITE);
                GUI_DispStringHCenterAt("Hold K1: Next Page", 120, 292);
            }
            else
            {
                /* ===== Sensor page: temperature / humidity / steps ===== */
                GUI_SetColor(GUI_WHITE);
                GUI_SetFont(GUI_FONT_24B_1);
                GUI_DispStringAt("MONITOR", 10, 10);

                /* temperature card */
                GUI_SetColor(GUI_DARKBLUE);
                GUI_FillRect(CARD_TEMP_X, CARD_TEMP_Y,
                             CARD_TEMP_X + CARD_TEMP_W - 1, CARD_TEMP_Y + CARD_TEMP_H - 1);
                GUI_SetColor(GUI_WHITE);
                GUI_DrawRect(CARD_TEMP_X, CARD_TEMP_Y,
                             CARD_TEMP_X + CARD_TEMP_W - 1, CARD_TEMP_Y + CARD_TEMP_H - 1);
                GUI_SetFont(GUI_FONT_16_1);
                GUI_DispStringHCenterAt("TEMP", CARD_TEMP_X + CARD_TEMP_W / 2, CARD_TEMP_Y + 8);
                GUI_DispStringHCenterAt("C",    CARD_TEMP_X + CARD_TEMP_W / 2, CARD_TEMP_Y + 84);

                /* humidity card */
                GUI_SetColor(GUI_DARKBLUE);
                GUI_FillRect(CARD_HUMI_X, CARD_HUMI_Y,
                             CARD_HUMI_X + CARD_HUMI_W - 1, CARD_HUMI_Y + CARD_HUMI_H - 1);
                GUI_SetColor(GUI_WHITE);
                GUI_DrawRect(CARD_HUMI_X, CARD_HUMI_Y,
                             CARD_HUMI_X + CARD_HUMI_W - 1, CARD_HUMI_Y + CARD_HUMI_H - 1);
                GUI_SetFont(GUI_FONT_16_1);
                GUI_DispStringHCenterAt("HUMI", CARD_HUMI_X + CARD_HUMI_W / 2, CARD_HUMI_Y + 8);
                GUI_DispStringHCenterAt("%RH",  CARD_HUMI_X + CARD_HUMI_W / 2, CARD_HUMI_Y + 84);

                /* steps card */
                GUI_SetColor(GUI_DARKBLUE);
                GUI_FillRect(CARD_STEP_X, CARD_STEP_Y,
                             CARD_STEP_X + CARD_STEP_W - 1, CARD_STEP_Y + CARD_STEP_H - 1);
                GUI_SetColor(GUI_WHITE);
                GUI_DrawRect(CARD_STEP_X, CARD_STEP_Y,
                             CARD_STEP_X + CARD_STEP_W - 1, CARD_STEP_Y + CARD_STEP_H - 1);
                GUI_SetFont(GUI_FONT_16_1);
                GUI_DispStringAt("STEPS", CARD_STEP_X + 10, CARD_STEP_Y + 8);

                GUI_SetColor(GUI_WHITE);
                GUI_SetFont(GUI_FONT_16_1);
                GUI_DispStringHCenterAt("K1:Beep K2:LED Hold:Page", 120, 296);
            }

            frame_drawn = 1;
        }

        /* ---- dynamic values: partial update only when value changes ---- */
        if (g_ui_mode == 1)
        {
            if (g_dht_ok) sprintf(buf, "%d", (int)g_temp);
            else          strcpy(buf, "--");
            if (strcmp(buf, s_temp) != 0)
            {
                GUI_SetColor(GUI_DARKBLUE);
                GUI_FillRect(CARD_TEMP_X + 4, CARD_TEMP_Y + 34,
                             CARD_TEMP_X + CARD_TEMP_W - 5, CARD_TEMP_Y + 76);
                GUI_SetColor(GUI_WHITE);
                GUI_SetFont(GUI_FONT_24B_1);
                GUI_DispStringHCenterAt(buf, CARD_TEMP_X + CARD_TEMP_W / 2, CARD_TEMP_Y + 42);
                strcpy(s_temp, buf);
            }

            if (g_dht_ok) sprintf(buf, "%d", (int)g_humi);
            else          strcpy(buf, "--");
            if (strcmp(buf, s_humi) != 0)
            {
                GUI_SetColor(GUI_DARKBLUE);
                GUI_FillRect(CARD_HUMI_X + 4, CARD_HUMI_Y + 34,
                             CARD_HUMI_X + CARD_HUMI_W - 5, CARD_HUMI_Y + 76);
                GUI_SetColor(GUI_WHITE);
                GUI_SetFont(GUI_FONT_24B_1);
                GUI_DispStringHCenterAt(buf, CARD_HUMI_X + CARD_HUMI_W / 2, CARD_HUMI_Y + 42);
                strcpy(s_humi, buf);
            }

            sprintf(buf, "%lu", (unsigned long)g_step_count);
            if (strcmp(buf, s_step) != 0)
            {
                GUI_SetColor(GUI_DARKBLUE);
                GUI_FillRect(CARD_STEP_X + 6, CARD_STEP_Y + 32,
                             CARD_STEP_X + CARD_STEP_W - 7, CARD_STEP_Y + 72);
                GUI_SetColor(GUI_YELLOW);
                GUI_SetFont(GUI_FONT_24B_1);
                GUI_DispStringHCenterAt(buf, CARD_STEP_X + CARD_STEP_W / 2, CARD_STEP_Y + 38);
                strcpy(s_step, buf);
            }

            sprintf(buf, g_mpu_ok ? "MPU OK" : "NO SIGNAL");
            if (strcmp(buf, s_ok) != 0)
            {
                GUI_SetColor(GUI_DARKBLUE);
                GUI_FillRect(CARD_STEP_X + 6, CARD_STEP_Y + 78,
                             CARD_STEP_X + CARD_STEP_W - 7, CARD_STEP_Y + 100);
                GUI_SetColor(g_mpu_ok ? GUI_GREEN : GUI_RED);
                GUI_SetFont(GUI_FONT_16_1);
                GUI_DispStringAt(buf, CARD_STEP_X + 10, CARD_STEP_Y + 82);
                strcpy(s_ok, buf);
            }
        }

        if ((loops++ % 100U) == 0U)
            USART1_SendStr("GUI loop alive\r\n");

        vTaskDelay(pdMS_TO_TICKS(30));
    }
}

/* ========================= Task: DHT11 ========================= */
static void Task_DHT(void *arg)
{
    uint8_t humi = 0, temp = 0, ok;
    (void)arg;
    vTaskDelay(pdMS_TO_TICKS(2000));     /* DHT11 上电稳定 + 两次采样间隔 >=2s */
    for (;;)
    {
        vTaskSuspendAll();
        ok = DHT11_ReadData(&humi, &temp);
        xTaskResumeAll();
        if (!ok)
        {
            /* 失败后等 1s 再重试一次，避免接触/时序抖动导致一直显示 -- */
            vTaskDelay(pdMS_TO_TICKS(1000));
            vTaskSuspendAll();
            ok = DHT11_ReadData(&humi, &temp);
            xTaskResumeAll();
        }
        if (ok)
        {
            g_temp = temp;
            g_humi = humi;
            g_dht_ok = 1;
            USART1_SendStr("Temp: ");
            USART1_SendU8(temp);
            USART1_SendStr(" C  Hum: ");
            USART1_SendU8(humi);
            USART1_SendStr(" %RH\r\n");
        }
        else
        {
            g_dht_ok = 0;
            USART1_SendStr("DHT11 error, check wiring (PE6=");
            USART1_SendInt((int32_t)GPIO_ReadInputDataBit(DHT11_PORT, DHT11_PIN));
            USART1_SendStr(" err=");
            USART1_SendInt((int32_t)g_dht_err);
            USART1_SendStr(")\r\n");
        }
        vTaskDelay(pdMS_TO_TICKS(2000)); /* DHT11 两次采样建议 >=2s，避免 1s 采样报错 */
    }
}

/* ========================= Task: MPU6050 step counting ========================= */
static void Task_MPU(void *arg)
{
    int16_t ax, ay, az, gx, gy, gz;
    int32_t ax_mg, ay_mg, az_mg, mag_mg;
    int32_t base_mg = 0;
    int32_t dev_mg;
    uint32_t now;
    uint8_t  mpu_inited = 0;
    uint8_t  base_ready = 0;
    uint8_t  fail_count = 0;
    uint8_t  step_armed = 1;
    uint32_t last_step_tick = 0;
    uint32_t last_dbg_tick = 0;
    (void)arg;

    vTaskDelay(pdMS_TO_TICKS(100));

    for (;;)
    {
        if (!mpu_inited)
        {
            if (MPU6050_Init())
            {
                mpu_inited = 1;
                g_mpu_ok = 1;
                base_ready = 0;
                step_armed = 1;
                fail_count = 0;
                USART1_SendStr("MPU6050 init OK\r\n");
                vTaskDelay(pdMS_TO_TICKS(50));
            }
            else
            {
                g_mpu_ok = 0;
                USART1_SendStr("MPU6050 init FAIL\r\n");
                vTaskDelay(pdMS_TO_TICKS(2000));
                continue;
            }
        }

        if (MPU6050_ReadRaw(&ax, &ay, &az, &gx, &gy, &gz))
        {
            fail_count = 0;
            g_mpu_ok = 1;
            g_acc_x = ax;  g_acc_y = ay;  g_acc_z = az;

            ax_mg = accel_mg(ax);
            ay_mg = accel_mg(ay);
            az_mg = accel_mg(az);
            mag_mg = (int32_t)isqrt32((uint32_t)(ax_mg*ax_mg + ay_mg*ay_mg + az_mg*az_mg));

            if (!base_ready)
            {
                base_mg = mag_mg;
                base_ready = 1;
            }

            dev_mg = mag_mg - base_mg;
            now = xTaskGetTickCount();

            /* 步行时合成重力加速度会出现向上的波峰：
               相对慢速基线的增量超过 140mg 且距上一步 >250ms 记一步；
               回落到 +60mg 以下重新武装，避免一步被重复计数。 */
            if (step_armed && dev_mg > 140 &&
                (now - last_step_tick) >= pdMS_TO_TICKS(250))
            {
                g_step_count++;
                step_armed = 0;
                last_step_tick = now;
                USART1_SendStr("STEP\r\n");
            }
            if (!step_armed && dev_mg < 60)
            {
                step_armed = 1;
            }

            /* 慢速自适应基线，跟随传感器零偏/慢变姿态，不吞掉脚步波峰 */
            if (step_armed && dev_mg < 60 && dev_mg > -60)
            {
                base_mg += (mag_mg - base_mg) / 64;
            }

            if ((now - last_dbg_tick) >= pdMS_TO_TICKS(2000))
            {
                last_dbg_tick = now;
                USART1_SendStr("MPU mag=");
                USART1_SendInt(mag_mg);
                USART1_SendStr(" base=");
                USART1_SendInt(base_mg);
                USART1_SendStr(" steps=");
                USART1_SendInt((int32_t)g_step_count);
                USART1_SendStr("\r\n");
            }
        }
        else
        {
            g_mpu_ok = 0;
            if (++fail_count >= 5)
            {
                fail_count = 0;
                mpu_inited = 0;
                g_mpu_ok = 0;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

/* ========================= Task: heartbeat ========================= */
static void Task_Heart(void *arg)
{
    (void)arg;
    for (;;)
    {
        USART1_SendStr("heartbeat\r\n");
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

/* ========================= USART1 IRQ ========================= */
void USART1_IRQHandler(void)
{
    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
    {
        g_rx_cmd  = (char)USART_ReceiveData(USART1);
        g_rx_flag = 1;
    }
    if (USART_GetFlagStatus(USART1, USART_FLAG_ORE) != RESET)
    {
        (void)USART1->SR;
        (void)USART1->DR;
    }
}

/* ========================= main ========================= */
int main(void)
{
    RGB_GPIO_Init();
    RGB_SetColor(0);                /* 上电保证 RGB 灯全灭 */
    Buzzer_GPIO_Init();
    Key_GPIO_Init();
    LCD_Backlight_On();
    USART1_Init(115200);
    DHT11_Init();
    /* 开机蜂鸣器短鸣 80ms，便于确认蜂鸣器硬件工作正常 */
    Buzzer_Set(1);
    DHT11_Delay_ms(80);
    Buzzer_Set(0);

    USART1_SendStr("FreeRTOS + STemWin start\r\n");

    xTaskCreate(Task_CmdRx, "Cmd",   128, NULL, 4, &hCmdRx);
    xTaskCreate(Task_Key,   "Key",   128, NULL, 4, &hKey);
    xTaskCreate(Task_RGB,   "RGB",   128, NULL, 3, &hRGB);
    xTaskCreate(Task_Beep,  "Beep",  128, NULL, 3, &hBeep);
    xTaskCreate(Task_GUI,   "GUI",   1024, NULL, 3, &hGUI);
    xTaskCreate(Task_DHT,   "DHT",   192, NULL, 2, &hDHT);
    xTaskCreate(Task_MPU,   "MPU",   192, NULL, 2, &hMPU);
    xTaskCreate(Task_Heart, "Heart", 128, NULL, 1, &hHeart);

    vTaskStartScheduler();
    for (;;) {}
}
