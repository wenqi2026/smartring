/**
 ******************************************************************************
 * @file    bsp_dht11.c
 * @brief   DHT11 温湿度传感器驱动，数据引脚 PE6
 *          （原理图 DHT11/DS18B20 接口 U16，板上 4.7k 上拉到 3V3）
 *
 * 通信协议（单总线）：
 *   主机起始信号：拉低 >=18ms，再拉高 20~40us
 *   DHT11 响应：  80us 低 + 80us 高
 *   数据位：      50us 低电平，高电平 26~28us 为 0，约 70us 为 1
 *   一帧 40bit：  湿度整数、湿度小数、温度整数、温度小数、校验和
 ******************************************************************************
 */

#include "bsp_dht11.h"

/* DWT 周期计数器寄存器（本工程 CMSIS 头文件未提供结构体，按地址直接访问） */
#define DEMCR_REG     (*(volatile uint32_t *)0xE000EDFC)
#define DWT_CTRL_REG  (*(volatile uint32_t *)0xE0001000)
#define DWT_CYCCNT    (*(volatile uint32_t *)0xE0001004)

/* ---------------- 引脚方向切换 ---------------- */

static void DHT11_GPIO_Out(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    GPIO_InitStructure.GPIO_Pin   = DHT11_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(DHT11_PORT, &GPIO_InitStructure);
}

static void DHT11_GPIO_In(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    GPIO_InitStructure.GPIO_Pin  = DHT11_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(DHT11_PORT, &GPIO_InitStructure);
}

/* ---------------- 精准延时（DWT 周期计数，72MHz） ---------------- */

void DHT11_Delay_us(uint32_t us)
{
    uint32_t start = DWT_CYCCNT;
    while ((DWT_CYCCNT - start) < (us * 72U))
    {
    }
}

void DHT11_Delay_ms(uint32_t ms)
{
    while (ms--)
    {
        DHT11_Delay_us(1000);
    }
}

/* ---------------- 内部读时序 ---------------- */

/**
 * @brief 等待 DHT11 响应信号，返回 0=正常，1=超时
 */
static uint8_t DHT11_CheckResponse(void)
{
    uint16_t timeout = 0;

    /* 等待 DHT11 拉低（约 80us） */
    while (GPIO_ReadInputDataBit(DHT11_PORT, DHT11_PIN) == SET)
    {
        if (++timeout > 1000) return 1;
    }
    timeout = 0;
    /* 等待低电平结束（约 80us） */
    while (GPIO_ReadInputDataBit(DHT11_PORT, DHT11_PIN) == RESET)
    {
        if (++timeout > 1000) return 1;
    }
    timeout = 0;
    /* 等待高电平结束（约 80us） */
    while (GPIO_ReadInputDataBit(DHT11_PORT, DHT11_PIN) == SET)
    {
        if (++timeout > 1000) return 1;
    }
    return 0;
}

/**
 * @brief 读取一个字节（高位在前）
 */
static uint8_t DHT11_ReadByte(void)
{
    uint8_t i, dat = 0;

    for (i = 0; i < 8; i++)
    {
        uint16_t timeout = 0;

        /* 等待 50us 低电平结束 */
        while (GPIO_ReadInputDataBit(DHT11_PORT, DHT11_PIN) == RESET)
        {
            if (++timeout > 1000) break;
        }

        /* 延时 30us 后判断电平：高电平持续长 -> 1，短 -> 0 */
        DHT11_Delay_us(30);
        dat <<= 1;
        if (GPIO_ReadInputDataBit(DHT11_PORT, DHT11_PIN) == SET)
        {
            dat |= 1;
            timeout = 0;
            while (GPIO_ReadInputDataBit(DHT11_PORT, DHT11_PIN) == SET)
            {
                if (++timeout > 1000) break;
            }
        }
    }
    return dat;
}

/* ---------------- 对外接口 ---------------- */

/**
 * @brief 初始化 DHT11 引脚与 DWT 延时计数器
 */
uint8_t DHT11_Init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOE, ENABLE);

    /* 使能 DWT 周期计数器 */
    DEMCR_REG    |= (1UL << 24);
    DWT_CYCCNT    = 0;
    DWT_CTRL_REG |= 1UL;

    DHT11_GPIO_Out();
    GPIO_SetBits(DHT11_PORT, DHT11_PIN);

    /* 上电后等待传感器稳定 */
    DHT11_Delay_ms(1000);
    return 1;
}

/**
 * @brief 读取温湿度
 * @param humi 输出湿度（%RH，0~99）
 * @param temp 输出温度（摄氏度，0~99）
 * @retval 1=读取成功且校验通过；0=无响应或校验错误
 */
uint8_t DHT11_ReadData(uint8_t *humi, uint8_t *temp)
{
    uint8_t buf[5];
    uint8_t i;

    /* 主机起始信号：拉低 20ms */
    DHT11_GPIO_Out();
    GPIO_ResetBits(DHT11_PORT, DHT11_PIN);
    DHT11_Delay_ms(20);

    /* 释放总线，拉高 30us 后切输入 */
    GPIO_SetBits(DHT11_PORT, DHT11_PIN);
    DHT11_Delay_us(30);
    DHT11_GPIO_In();

    /* 等待响应 */
    if (DHT11_CheckResponse())
    {
        return 0;
    }

    /* 读 5 字节 */
    for (i = 0; i < 5; i++)
    {
        buf[i] = DHT11_ReadByte();
    }

    /* 校验和：前四字节之和的低 8 位 == 第五字节 */
    if ((uint8_t)(buf[0] + buf[1] + buf[2] + buf[3]) != buf[4])
    {
        return 0;
    }

    *humi = buf[0];
    *temp = buf[2];
    return 1;
}
