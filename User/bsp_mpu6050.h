#ifndef __BSP_MPU6050_H
#define __BSP_MPU6050_H

#include "stm32f10x.h"

/*
 * MPU6050 (6050) IMU driver, bit-banged soft I2C.
 *   SCL -> PB6  (board I2C1 header, shared with onboard EEPROM 0x50)
 *   SDA -> PB7  (external 4.7k pull-up to 3V3 on the board)
 *   AD0 -> GND, 7-bit address 0x68
 *
 * Sensitivity (default range):
 *   Accel +/-2g  : 16384 LSB/g
 *   Gyro  +/-250dps : 131 LSB/dps
 */

uint8_t MPU6050_Init(void);
uint8_t MPU6050_ReadRaw(int16_t *ax, int16_t *ay, int16_t *az,
                        int16_t *gx, int16_t *gy, int16_t *gz);

#endif
