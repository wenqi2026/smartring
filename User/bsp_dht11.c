/**
 ******************************************************************************
 * @file    bsp_dht11.c
 * @brief   DHT11 ��ʪ�ȴ������������������� PE6
 *          ��ԭ��ͼ DHT11/DS18B20 �ӿ� U16������ 4.7k ������ 3V3��
 *
 * ͨ��Э�飨�����ߣ���
 *   ������ʼ�źţ����� >=18ms�������� 20~40us
 *   DHT11 ��Ӧ��  80us �� + 80us ��
 *   ����λ��      50us �͵�ƽ���ߵ�ƽ 26~28us Ϊ 0��Լ 70us Ϊ 1
 *   һ֡ 40bit��  ʪ��������ʪ��С�����¶��������¶�С����У���
 ******************************************************************************
 */

#include "bsp_dht11.h"

volatile uint8_t g_dht_err = 0;

/* DWT ���ڼ������Ĵ����������� CMSIS ͷ�ļ�δ�ṩ�ṹ�壬����ֱַ�ӷ��ʣ� */
#define DEMCR_REG     (*(volatile uint32_t *)0xE000EDFC)
#define DWT_CTRL_REG  (*(volatile uint32_t *)0xE0001000)
#define DWT_CYCCNT    (*(volatile uint32_t *)0xE0001004)

/* ---------------- ���ŷ����л� ---------------- */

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

/* ---------------- ��׼��ʱ��DWT ���ڼ�����72MHz�� ---------------- */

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

/* ---------------- �ڲ���ʱ�� ---------------- */

/**
 * @brief �ȴ� DHT11 ��Ӧ�źţ����� 0=������1=��ʱ
 */
static uint8_t DHT11_CheckResponse(void)
{
    uint16_t timeout = 0;

    /* �ȴ� DHT11 ���ͣ�Լ 80us�� */
    while (GPIO_ReadInputDataBit(DHT11_PORT, DHT11_PIN) == SET)
    {
        if (++timeout > 1000) { g_dht_err = 1; return 1; }
    }
    timeout = 0;
    /* �ȴ��͵�ƽ������Լ 80us�� */
    while (GPIO_ReadInputDataBit(DHT11_PORT, DHT11_PIN) == RESET)
    {
        if (++timeout > 1000) { g_dht_err = 1; return 1; }
    }
    timeout = 0;
    /* �ȴ��ߵ�ƽ������Լ 80us�� */
    while (GPIO_ReadInputDataBit(DHT11_PORT, DHT11_PIN) == SET)
    {
        if (++timeout > 1000) { g_dht_err = 1; return 1; }
    }
    return 0;
}

/**
 * @brief ��ȡһ���ֽڣ���λ��ǰ��
 */
static uint8_t DHT11_ReadByte(void)
{
    uint8_t i, dat = 0;

    for (i = 0; i < 8; i++)
    {
        uint16_t timeout = 0;

        /* �ȴ� 50us �͵�ƽ���� */
        while (GPIO_ReadInputDataBit(DHT11_PORT, DHT11_PIN) == RESET)
        {
            if (++timeout > 1000) break;
        }

        /* ��ʱ 30us ���жϵ�ƽ���ߵ�ƽ������ -> 1���� -> 0 */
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

/* ---------------- ����ӿ� ---------------- */

/**
 * @brief ��ʼ�� DHT11 ������ DWT ��ʱ������
 */
uint8_t DHT11_Init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOE, ENABLE);

    /* ʹ�� DWT ���ڼ����� */
    DEMCR_REG    |= (1UL << 24);
    DWT_CYCCNT    = 0;
    DWT_CTRL_REG |= 1UL;

    DHT11_GPIO_Out();
    GPIO_SetBits(DHT11_PORT, DHT11_PIN);

    /* �ϵ��ȴ��������ȶ� */
    DHT11_Delay_ms(1000);
    return 1;
}

/**
 * @brief ��ȡ��ʪ��
 * @param humi ���ʪ�ȣ�%RH��0~99��
 * @param temp ����¶ȣ����϶ȣ�0~99��
 * @retval 1=��ȡ�ɹ���У��ͨ����0=����Ӧ��У�����
 */
uint8_t DHT11_ReadData(uint8_t *humi, uint8_t *temp)
{
    uint8_t buf[5];
    uint8_t i;

    /* ������ʼ�źţ����� 20ms */
    DHT11_GPIO_Out();
    GPIO_ResetBits(DHT11_PORT, DHT11_PIN);
    DHT11_Delay_ms(20);

    /* �ͷ����ߣ����� 30us �������� */
    GPIO_SetBits(DHT11_PORT, DHT11_PIN);
    DHT11_Delay_us(30);
    DHT11_GPIO_In();

    /* �ȴ���Ӧ */
    if (DHT11_CheckResponse())
    {
        return 0;
    }

    /* �� 5 �ֽ� */
    for (i = 0; i < 5; i++)
    {
        buf[i] = DHT11_ReadByte();
    }

    /* У��ͣ�ǰ���ֽ�֮�͵ĵ� 8 λ == �����ֽ� */
    if ((uint8_t)(buf[0] + buf[1] + buf[2] + buf[3]) != buf[4])
    {
        g_dht_err = 4;
        return 0;
    }

    g_dht_err = 0;
    *humi = buf[0];
    *temp = buf[2];
    return 1;
}
