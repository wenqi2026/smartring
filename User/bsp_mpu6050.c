/**
 ******************************************************************************
 * @file    bsp_mpu6050.c
 * @brief   MPU6050 (6050) IMU over bit-banged soft I2C.
 *          SCL=PB6, SDA=PB7, open-drain with board pull-ups.
 *
 *          Registers:
 *            0x1A ACCEL_CONFIG  +/-2g
 *            0x1B GYRO_CONFIG   +/-250 dps
 *            0x3B ACCEL_XOUT_H  (6 accel bytes, 2 temp bytes, 6 gyro bytes)
 *            0x6B PWR_MGMT_1
 *            0x75 WHO_AM_I      -> 0x68
 ******************************************************************************
 */

#include "bsp_mpu6050.h"

#define MPU_SCL_PORT   GPIOB
#define MPU_SCL_PIN    GPIO_Pin_6
#define MPU_SDA_PORT   GPIOB
#define MPU_SDA_PIN    GPIO_Pin_7

#define MPU_ADDR_W     0xD0U   /* (0x68 << 1) | write */
#define MPU_ADDR_R     0xD1U   /* (0x68 << 1) | read  */

#define REG_ACCEL_XOUT_H  0x3BU
#define REG_ACCEL_CONFIG  0x1AU
#define REG_GYRO_CONFIG   0x1BU
#define REG_PWR_MGMT_1    0x6BU
#define REG_WHO_AM_I      0x75U

/* ------------------------- soft I2C primitives ------------------------- */

static void i2c_delay(void)
{
    volatile uint32_t d = 8U;
    while (d--) { }
}

static void scl_set(uint8_t v)
{
    if (v) GPIO_SetBits(MPU_SCL_PORT, MPU_SCL_PIN);
    else   GPIO_ResetBits(MPU_SCL_PORT, MPU_SCL_PIN);
}

static void sda_set(uint8_t v)
{
    if (v) GPIO_SetBits(MPU_SDA_PORT, MPU_SDA_PIN);
    else   GPIO_ResetBits(MPU_SDA_PORT, MPU_SDA_PIN);
}

static uint8_t sda_get(void)
{
    return GPIO_ReadInputDataBit(MPU_SDA_PORT, MPU_SDA_PIN);
}

static void i2c_start(void)
{
    sda_set(1);
    scl_set(1);
    i2c_delay();
    sda_set(0);              /* SDA falls while SCL high */
    i2c_delay();
    scl_set(0);
    i2c_delay();
}

static void i2c_stop(void)
{
    sda_set(0);
    scl_set(1);
    i2c_delay();
    sda_set(1);              /* SDA rises while SCL high */
    i2c_delay();
}

/* Send one byte; return 0 = ACK, 1 = NACK */
static uint8_t i2c_write_byte(uint8_t b)
{
    uint8_t i;
    uint8_t ack;

    for (i = 0; i < 8; i++)
    {
        sda_set((b & 0x80U) ? 1U : 0U);
        i2c_delay();
        scl_set(1);
        i2c_delay();
        scl_set(0);
        i2c_delay();
        b <<= 1;
    }

    sda_set(1);              /* release SDA for ACK */
    i2c_delay();
    scl_set(1);
    i2c_delay();
    ack = sda_get();         /* 0 = acknowledged */
    scl_set(0);
    i2c_delay();
    return ack;
}

/* Read one byte; ack = 0 send ACK, ack = 1 send NACK */
static uint8_t i2c_read_byte(uint8_t ack)
{
    uint8_t i;
    uint8_t b = 0;

    sda_set(1);
    for (i = 0; i < 8; i++)
    {
        b <<= 1;
        scl_set(1);
        i2c_delay();
        if (sda_get()) b |= 1U;
        scl_set(0);
        i2c_delay();
    }

    sda_set(ack ? 1U : 0U);  /* ACK pulls SDA low */
    i2c_delay();
    scl_set(1);
    i2c_delay();
    scl_set(0);
    i2c_delay();
    sda_set(1);
    return b;
}

static uint8_t mpu_write_reg(uint8_t reg, uint8_t val)
{
    i2c_start();
    if (i2c_write_byte(MPU_ADDR_W)) { i2c_stop(); return 0; }
    if (i2c_write_byte(reg))        { i2c_stop(); return 0; }
    if (i2c_write_byte(val))        { i2c_stop(); return 0; }
    i2c_stop();
    return 1;
}

static uint8_t mpu_read_regs(uint8_t reg, uint8_t *buf, uint8_t len)
{
    uint8_t i;

    i2c_start();
    if (i2c_write_byte(MPU_ADDR_W)) { i2c_stop(); return 0; }
    if (i2c_write_byte(reg))         { i2c_stop(); return 0; }

    i2c_start();                     /* repeated start */
    if (i2c_write_byte(MPU_ADDR_R)) { i2c_stop(); return 0; }

    for (i = 0; i < len; i++)
    {
        buf[i] = i2c_read_byte((i == len - 1U) ? 1U : 0U);
    }

    i2c_stop();
    return 1;
}

/* ------------------------- public interface ------------------------- */

static void mpu_gpio_init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    gpio.GPIO_Pin   = GPIO_Pin_6 | GPIO_Pin_7;
    gpio.GPIO_Mode  = GPIO_Mode_Out_OD;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &gpio);
    GPIO_SetBits(GPIOB, GPIO_Pin_6 | GPIO_Pin_7);
}

uint8_t MPU6050_Init(void)
{
    uint8_t who = 0;
    uint8_t i;
    uint32_t settle = 300000U;

    mpu_gpio_init();

    /* I2C bus recovery: 9 SCL pulses in case a previous reset left SDA low */
    for (i = 0; i < 9U; i++)
    {
        scl_set(0);
        i2c_delay();
        scl_set(1);
        i2c_delay();
    }
    i2c_stop();

    while (settle--) { }            /* let module power up */

    /* Reset then wake (PLL with X gyro clock) */
    mpu_write_reg(REG_PWR_MGMT_1, 0x80U);
    settle = 200000U;
    while (settle--) { }
    mpu_write_reg(REG_PWR_MGMT_1, 0x00U);
    settle = 50000U;
    while (settle--) { }

    mpu_write_reg(REG_ACCEL_CONFIG, 0x00U); /* +/-2g    */
    mpu_write_reg(REG_GYRO_CONFIG, 0x00U);  /* +/-250dps */

    if (!mpu_read_regs(REG_WHO_AM_I, &who, 1U)) return 0;
    /* MPU6050 = 0x68, some MPU6500/clone modules return 0x70/0x71/0x98;
       any valid non-floating value means the I2C device responded. */
    if (who == 0x00U || who == 0xFFU) return 0;
    return 1;
}

uint8_t MPU6050_ReadRaw(int16_t *ax, int16_t *ay, int16_t *az,
                        int16_t *gx, int16_t *gy, int16_t *gz)
{
    uint8_t b[14];

    if (!mpu_read_regs(REG_ACCEL_XOUT_H, b, 14U)) return 0;

    *ax = (int16_t)((b[0] << 8) | b[1]);
    *ay = (int16_t)((b[2] << 8) | b[3]);
    *az = (int16_t)((b[4] << 8) | b[5]);
    /* b[6], b[7] = internal temperature, skipped */
    *gx = (int16_t)((b[8]  << 8) | b[9]);
    *gy = (int16_t)((b[10] << 8) | b[11]);
    *gz = (int16_t)((b[12] << 8) | b[13]);
    return 1;
}
