#ifndef LIS3MDL_H
#define LIS3MDL_H

#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include "I2C_suite.h"

#define MAG_SLAVE_ADDR (0x1C << 1)
#define MAG_WHOAMI 0x0F
#define MAG_CHIP_ID 0x3D

#define MAG_SCALE_4G 0x00
#define MAG_SCALE_8G (1 << 5)
#define MAG_SCALE_12G (2 << 5)
#define MAG_SCALE_16G (3 << 5)

#define MAG_CTRL1 0x20
#define MAG_CTRL2 0x21
#define MAG_CTRL3 0x22
#define MAG_CTRL4 0x23
#define MAG_CTRL5 0x24

#define MAG_ODR_0_625 (0 << 2)
#define MAG_ODR_1_25 (1 << 2)
#define MAG_ODR_2_5 (2 << 2)
#define MAG_ODR_5 (3 << 2)
#define MAG_ODR_10 (4 << 2)
#define MAG_ODR_20 (5 << 2)
#define MAG_ODR_40 (6 << 2)
#define MAG_ODR_80 (7 << 2)

#define MAG_OUT_X_L 0x28
#define MAG_OUT_X_H 0x29
#define MAG_OUT_Y_L 0x2A
#define MAG_OUT_Y_H 0x2B
#define MAG_OUT_Z_L 0x2C
#define MAG_OUT_Z_H 0x2D

// hard and soft iron offset values
#define MAG_OFFSET_H_X -0.415370f
#define MAG_OFFSET_H_Y -0.066756f
#define MAG_OFFSET_H_Z 0.644734f

#define MAG_OFFSET_S_11 0.953987f
#define MAG_OFFSET_S_12 0.041128f
#define MAG_OFFSET_S_13 -0.049856f
#define MAG_OFFSET_S_22 0.973535f
#define MAG_OFFSET_S_23 -0.016018f
#define MAG_OFFSET_S_33 1.091937f




typedef enum
{
    MAG_OK,
    MAG_NOT_OK,
} mag_status_t;

mag_status_t LIS3MDL_init(uint8_t odr, uint8_t scale);
void LIS3MDL_read(float *data);

#endif
