/**
 ******************************************************************************
 * @file    main.c
 * @brief   FreeRTOS + STemWin on STM32F103VET6 (72MHz)
 *
 *  Tasks:
 *   Task_CmdRx  prio 4  USART1 char command: 1 RGB ON / 2 RGB OFF /
 *                        3 Buzzer ON / 4 Buzzer OFF, other chars no action
 *   Task_Key    prio 4  K1 (PA0) scan, one event per press -> change LCD color
 *   Task_RGB    prio 3  RGB refresh (PB5/PB0/PB1, active low)
 *   Task_Beep   prio 3   Buzzer refresh (PA8, high active)
 *   Task_GUI    prio 3   STemWin: show temp/humi/uptime, background color
 *   Task_DHT    prio 2   DHT11 (PE6) sample every 2 s, print over USART1
 *   Task_Heart  prio 1   heartbeat indicator
 *
 *  USART1: 115200-8-N-1
 ******************************************************************************
 */

#include "stm32f10x.h"
#include "FreeRTOS.h"
#include "task.h"
#include "GUI.h"
#include "bsp_dht11.h"
#include "bsp_ili9341_lcd_emwin.h"
#include <stdio.h>

/* ------------------------- hardware definitions ------------------------- */
#define RGB_PORT        GPIOB
#define RGB_ALL_PINS    (GPIO_Pin_5 | GPIO_Pin_0 | GPIO_Pin_1)
#define BEEP_PORT       GPIOA
#define BEEP_PIN        GPIO_Pin_8
#define KEY_PORT        GPIOA
#define KEY_PIN         GPIO_Pin_0

/* ------------------------- task handles ------------------------- */
static TaskHandle_t hCmdRx;
static TaskHandle_t hKey;
static TaskHandle_t hRGB;
static TaskHandle_t hBeep;
static TaskHandle_t hGUI;
static TaskHandle_t hDHT;
static TaskHandle_t hHeart;

/* ------------------------- shared state ------------------------- */
volatile uint8_t g_rgb_on   = 0;
volatile uint8_t g_beep_on  = 0;
volatile char    g_rx_cmd   = 0;
volatile uint8_t g_rx_flag  = 0;

volatile uint8_t g_temp = 0;
volatile uint8_t g_humi = 0;

volatile uint8_t g_bg_index = 0;
volatile uint8_t g_k1_event = 0;

/* LCD background color palette, cycled by K1 */
static const GUI_COLOR g_bg_colors[] = {
    GUI_BLUE, GUI_GREEN, GUI_RED, GUI_YELLOW, GUI_CYAN, GUI_MAGENTA
};
#define BG_COLOR_NUM  (sizeof(g_bg_colors) / sizeof(g_bg_colors[0]))

/* ------------------------- GPIO init ------------------------- */

static void RGB_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    GPIO_InitStructure.GPIO_Pin   = RGB_ALL_PINS;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(RGB_PORT, &GPIO_InitStructure);
    GPIO_SetBits(RGB_PORT, RGB_ALL_PINS);
}

static void Buzzer_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    GPIO_InitStructure.GPIO_Pin   = BEEP_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BEEP_PORT, &GPIO_InitStructure);
    GPIO_ResetBits(BEEP_PORT, BEEP_PIN);
}

static void Key_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    GPIO_InitStructure.GPIO_Pin  = KEY_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(KEY_PORT, &GPIO_InitStructure);
}

/* ------------------------- USART1 ------------------------- */

static void USART1_Init(uint32_t baud)
{
    GPIO_InitTypeDef  GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef  NVIC_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA |
                           RCC_APB2Periph_USART1 |
                           RCC_APB2Periph_AFIO, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    USART_InitStructure.USART_BaudRate            = baud;
    USART_InitStructure.USART_WordLength           = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits             = USART_StopBits_1;
    USART_InitStructure.USART_Parity               = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl  = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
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
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET) {}
    USART_SendData(USART1, data);
}

static void USART1_SendStr(const char *str)
{
    while (*str != '\0')
    {
        USART1_SendByte((uint8_t)*str++);
    }
}

static void USART1_SendU8(uint8_t n)
{
    if (n >= 10)
    {
        USART1_SendByte((uint8_t)('0' + n / 10));
    }
    USART1_SendByte((uint8_t)('0' + n % 10));
}

/* ------------------------- Task 1: command receive ------------------------- */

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
                case '1':
                    g_rgb_on = 1;
                    USART1_SendStr("RGB ON\r\n");
                    break;
                case '2':
                    g_rgb_on = 0;
                    USART1_SendStr("RGB OFF\r\n");
                    break;
                case '3':
                    g_beep_on = 1;
                    USART1_SendStr("Buzzer ON\r\n");
                    break;
                case '4':
                    g_beep_on = 0;
                    USART1_SendStr("Buzzer OFF\r\n");
                    break;
                default:
                    break;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

/* ------------------------- Task 2: K1 scan ------------------------- */

static void Task_Key(void *arg)
{
    (void)arg;

    for (;;)
    {
        if (GPIO_ReadInputDataBit(KEY_PORT, KEY_PIN) == 0)
        {
            vTaskDelay(pdMS_TO_TICKS(20));              /* debounce */
            if (GPIO_ReadInputDataBit(KEY_PORT, KEY_PIN) == 0)
            {
                g_k1_event = 1;
                while (GPIO_ReadInputDataBit(KEY_PORT, KEY_PIN) == 0)
                {
                    vTaskDelay(pdMS_TO_TICKS(10));
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

/* ------------------------- Task 3: RGB refresh ------------------------- */

static void Task_RGB(void *arg)
{
    (void)arg;

    for (;;)
    {
        if (g_rgb_on)
        {
            GPIO_ResetBits(RGB_PORT, RGB_ALL_PINS);
        }
        else
        {
            GPIO_SetBits(RGB_PORT, RGB_ALL_PINS);
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

/* ------------------------- Task 4: buzzer refresh ------------------------- */

static void Task_Beep(void *arg)
{
    (void)arg;

    for (;;)
    {
        if (g_beep_on)
        {
            GPIO_SetBits(BEEP_PORT, BEEP_PIN);
        }
        else
        {
            GPIO_ResetBits(BEEP_PORT, BEEP_PIN);
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

/* ------------------------- Task 5: STemWin display ------------------------- */

static void Task_GUI(void *arg)
{
    uint32_t sec, hh, mm, ss;
    char buf[24];
    char idbuf[20];
    uint32_t loop_cnt = 0;
    (void)arg;

    USART1_SendStr("GUI: init start\r\n");
    /* STemWin 库 GUI_Init 内部有 CRC 外设自检(写0xf407a5c2、读回须为0xb5e8b5cd)，
       必须先使能 CRC 时钟；否则 CRC->DR 读回 0，自检失败会在库内死循环 */
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_CRC, ENABLE);
    GUI_Init();
    USART1_SendStr("GUI: init ok\r\n");
    sprintf(idbuf, "LCD ID: %04X\r\n", (unsigned)lcdid);
    USART1_SendStr(idbuf);

    for (;;)
    {
        if (g_k1_event)
        {
            g_k1_event = 0;
            g_bg_index = (g_bg_index + 1) % BG_COLOR_NUM;
        }

        GUI_SetBkColor(g_bg_colors[g_bg_index]);
        GUI_Clear();

        GUI_SetColor(GUI_WHITE);
        GUI_SetFont(GUI_FONT_24B_1);
        GUI_DispStringAt("FreeRTOS + STemWin", 10, 10);

        GUI_SetFont(GUI_FONT_16_1);

        GUI_DispStringAt("Temp: ", 20, 60);
        GUI_DispChar((char)('0' + g_temp / 10));
        GUI_DispChar((char)('0' + g_temp % 10));
        GUI_DispString(" C");

        GUI_DispStringAt("Humi: ", 20, 90);
        GUI_DispChar((char)('0' + g_humi / 10));
        GUI_DispChar((char)('0' + g_humi % 10));
        GUI_DispString(" %RH");

        sec = xTaskGetTickCount() / configTICK_RATE_HZ;
        hh  = sec / 3600;
        mm  = (sec % 3600) / 60;
        ss  = sec % 60;
        sprintf(buf, "%02lu:%02lu:%02lu", hh, mm, ss);
        GUI_DispStringAt("Uptime: ", 20, 120);
        GUI_DispString(buf);

        if ((loop_cnt++ % 5) == 0)
        {
            USART1_SendStr("GUI loop alive\r\n");
        }

        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

/* ------------------------- Task 6: DHT11 sample ------------------------- */

static void Task_DHT(void *arg)
{
    uint8_t humi = 0;
    uint8_t temp = 0;
    (void)arg;

    for (;;)
    {
        if (DHT11_ReadData(&humi, &temp))
        {
            g_temp = temp;
            g_humi = humi;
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
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}

/* ------------------------- Task 7: heartbeat ------------------------- */

static void Task_Heart(void *arg)
{
    (void)arg;

    for (;;)
    {
        USART1_SendStr("heartbeat\r\n");
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

/* ------------------------- USART1 IRQ ------------------------- */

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

/* ------------------------- main ------------------------- */

int main(void)
{
    RGB_GPIO_Init();
    Buzzer_GPIO_Init();
    Key_GPIO_Init();
    LCD_Backlight_On();          /* light LCD backlight early (PD12 active low) */
    USART1_Init(115200);
    DHT11_Init();

    USART1_SendStr("FreeRTOS: 7 tasks running\r\n");

    xTaskCreate(Task_CmdRx, "Cmd",  128, NULL, 4, &hCmdRx);
    xTaskCreate(Task_Key,   "Key",  128, NULL, 4, &hKey);
    xTaskCreate(Task_RGB,   "RGB",  128, NULL, 3, &hRGB);
    xTaskCreate(Task_Beep,   "Beep", 128, NULL, 3, &hBeep);
    xTaskCreate(Task_GUI,    "GUI",  512, NULL, 3, &hGUI);
    xTaskCreate(Task_DHT,    "DHT",  128, NULL, 2, &hDHT);
    xTaskCreate(Task_Heart,  "Heart",128, NULL, 1, &hHeart);

    vTaskStartScheduler();

    for (;;)
    {
    }
}
