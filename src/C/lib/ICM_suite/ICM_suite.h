#ifndef ICM_DRIVER_H
#define ICM_DRIVER_H

#include <stdint.h>

#include <stdbool.h>
#include "pin_definitions.h"
#include "SPI_suite.h"
#include "I2C_suite.h"

#define ICM_WHO_AM_I 0x00
#define ICM_SPI_COMM_TOUT 500

#define ICM_BANK_0 0x00
#define ICM_BANK_1 0x10
#define ICM_BANK_2 0x20
#define ICM_BANK_3 0x30

#define ICM_REG_BANK_SEL 0x7F
#define ICM_PWR_MGMT_1 0x06
#define ICM_USER_CTRL 0x03
#define ICM_GYRO_CONFIG_1 0x01
#define ICM_ACCEL_CONFIG 0x14
#define ICM_INT_PIN_CONFIG 0x0F
#define ICM_I2C_MST_CTRL 0x01
#define ICM_I2C_MST_DELAY_CTRL 0x02
#define ICM_I2C_SLV0_CTRL 0x05
#define ICM_I2C_SLV0_ADDR 0x03
#define ICM_I2C_SLV0_REG 0x04
#define ICM_I2C_SLV0_D0 0x06
#define ICM_I2C_ODR_CONFIG 0x00
#define ICM_LP_CONFIG 0x05
#define ICM_ODR_ALIGN_EN 0x09

#define ICM_GYRO_SCALE_250 0x00
#define ICM_GYRO_SCALE_500 0x02
#define ICM_GYRO_SCALE_1000 0x04
#define ICM_GYRO_SCALE_2000 0x06

#define ICM_ACCEL_SCALE_2 0x00
#define ICM_ACCEL_SCALE_4 0x02
#define ICM_ACCEL_SCALE_8 0x04
#define ICM_ACCEL_SCALE_16 0x06

// just add +1 for low
#define ICM_ACCEL_XOUT_H 0x2D   
#define ICM_ACCEL_YOUT_H 0x2F
#define ICM_ACCEL_ZOUT_H 0x31
#define ICM_GYRO_XOUT_H 0x33
#define ICM_GYRO_YOUT_H 0x35
#define ICM_GYRO_ZOUT_H 0x37

#define ICM_MAG_SLAVE_ADDR 0x0C
#define ICM_MAG_DATA_START_REG 0x10
#define ICM_MAG_CTRL2 0x31
#define ICM_MAG_CTRL3 0x32
#define ICM_MAG_WHOAMI 0x01
#define ICM_MAG_DATA_OUT_START_REG 0x10
#define ICM_MAG_DATA_READ_REG 0x3B

#define ICM_MAG_CONVERSION_CONSTANT 0.1499f

#define ICM_WHOAMI_VALUE 0xEA

typedef enum
{
    ICM_OK,
    ICM_NOT_OK

} ICM_status_t;

ICM_status_t ICM_initialize(uint8_t gyroScale, uint8_t accelScale);

float ICM_read_gyro(uint8_t axis);
float ICM_read_accel(uint8_t axis);

void ICM_read_accel_gyro(volatile float data[6]);
void ICM_read_accel_gyro_int(int16_t data[6]);

void ICM_read_mag(float data[3]);

#endif