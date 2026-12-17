/**
 ******************************************************************************
 * @file    main.c
 * @brief   FreeRTOS 五任务演示（野火指南者 STM32F103VET6, 72MHz）
 *
 * 任务划分：
 *   Task1 Task_CmdRx  优先级 4  串口命令接收解析（1/2/3/4）
 *   Task2 Task_RGB    优先级 3  RGB 灯状态刷新（PB5/PB0/PB1，低电平亮）
 *   Task3 Task_Beep   优先级 3  蜂鸣器状态刷新（PA8，高电平响）
 *   Task4 Task_DHT    优先级 2  DHT11 温湿度采集上报（PE6，2 秒一次）
 *   Task5 Task_Heart   优先级 1  心跳提示（1 秒一次）
 *
 * 串口命令：'1' RGB ON  '2' RGB OFF  '3' Buzzer ON  '4' Buzzer OFF
 *           其他字符不动作。USART1 115200-8-N-1。
 ******************************************************************************
 */

#include "stm32f10x.h"
#include "FreeRTOS.h"
#include "task.h"
#include "bsp_dht11.h"

/* ---------------- 引脚定义 ---------------- */
#define RGB_PORT        GPIOB
#define RGB_ALL_PINS    (GPIO_Pin_5 | GPIO_Pin_0 | GPIO_Pin_1)
#define BEEP_PORT       GPIOA
#define BEEP_PIN        GPIO_Pin_8

/* ---------------- 任务句柄 ---------------- */
static TaskHandle_t hCmdRx;
static TaskHandle_t hRGB;
static TaskHandle_t hBeep;
static TaskHandle_t hDHT;
static TaskHandle_t hHeart;

/* ---------------- 共享状态 ---------------- */
volatile uint8_t g_rgb_on  = 0;
volatile uint8_t g_beep_on = 0;
volatile char    g_rx_cmd   = 0;
volatile uint8_t g_rx_flag  = 0;

/* ---------------- GPIO 初始化 ---------------- */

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

/* ---------------- USART1（中断接收，阻塞发送） ---------------- */

static void USART1_Init(uint32_t baud)
{
    GPIO_InitTypeDef  GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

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

static void USART1_SendU8(uint8_t n)
{
    if (n >= 10)
    {
        USART1_SendByte((uint8_t)('0' + n / 10));
    }
    USART1_SendByte((uint8_t)('0' + n % 10));
}

/* ---------------- 任务 1：串口命令接收 ---------------- */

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

/* ---------------- 任务 2：RGB 灯刷新 ---------------- */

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

/* ---------------- 任务 3：蜂鸣器刷新 ---------------- */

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

/* ---------------- 任务 4：DHT11 温湿度采集 ---------------- */

static void Task_DHT(void *arg)
{
    uint8_t humi = 0;
    uint8_t temp = 0;
    (void)arg;

    for (;;)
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
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}

/* ---------------- 任务 5：心跳提示 ---------------- */

static void Task_Heart(void *arg)
{
    (void)arg;

    for (;;)
    {
        USART1_SendStr("heartbeat\r\n");
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

/* ---------------- USART1 中断 ---------------- */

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

/* ---------------- 主函数 ---------------- */

int main(void)
{
    RGB_GPIO_Init();
    Buzzer_GPIO_Init();
    USART1_Init(115200);
    DHT11_Init();

    USART1_SendStr("FreeRTOS: 5 tasks running\r\n");

    xTaskCreate(Task_CmdRx, "Cmd",  128, NULL, 4, &hCmdRx);
    xTaskCreate(Task_RGB,   "RGB",  128, NULL, 3, &hRGB);
    xTaskCreate(Task_Beep,  "Beep", 128, NULL, 3, &hBeep);
    xTaskCreate(Task_DHT,   "DHT",  128, NULL, 2, &hDHT);
    xTaskCreate(Task_Heart, "Heart",128, NULL, 1, &hHeart);

    vTaskStartScheduler();

    for (;;)
    {
    }
}
