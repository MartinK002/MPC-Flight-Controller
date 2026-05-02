#include "LIS3MDL_suite.h"

extern I2C_HandleTypeDef hi2c1;

static I2C_HandleTypeDef *mag_i2c = &hi2c1;

static float mag_scale_factor = 1.0f;


mag_status_t LIS3MDL_init(uint8_t odr, uint8_t scale)
{
    switch (scale)
    {
        case(MAG_SCALE_4G):  mag_scale_factor = 1/6842.0f; break;
        case(MAG_SCALE_8G):  mag_scale_factor = 1/3421.0f; break;
        case(MAG_SCALE_12G): mag_scale_factor = 1/2281.0f; break;
        case(MAG_SCALE_16G): mag_scale_factor = 1/1711.0f; break;
    }

    // verify connection
    uint8_t chipId = I2C_read(MAG_SLAVE_ADDR, MAG_WHOAMI, mag_i2c);
    if(chipId != MAG_CHIP_ID)
        return MAG_NOT_OK;
    
    HAL_Delay(10);

    // reboot and soft reset device
    uint8_t temp = (1 << 3) | (1 << 2);
    I2C_write(MAG_SLAVE_ADDR, MAG_CTRL2, temp, mag_i2c);
    HAL_Delay(10);

    // set odr and high performance mode
    I2C_write(MAG_SLAVE_ADDR, MAG_CTRL1, (1 << 6) | odr, mag_i2c);

    // set scale
    I2C_write(MAG_SLAVE_ADDR, MAG_CTRL2, scale, mag_i2c);

    // set to continuous conversion mode
    I2C_write(MAG_SLAVE_ADDR, MAG_CTRL3, 0, mag_i2c);

    // set z axis operating mode
    I2C_write(MAG_SLAVE_ADDR, MAG_CTRL4, (1 << 3), mag_i2c);

    // set block reads
    I2C_write(MAG_SLAVE_ADDR, MAG_CTRL5, (1 << 6), mag_i2c);

    HAL_Delay(20);

    return MAG_OK;

}


void LIS3MDL_read(float *data)
{
    uint8_t rx[6];
    HAL_I2C_Mem_Read(mag_i2c, MAG_SLAVE_ADDR, MAG_OUT_X_L | 0x80, I2C_MEMADD_SIZE_8BIT, rx, 6U, I2C_COMM_TOUT);
    
    data[0] = ((int16_t)(((uint16_t)rx[1] << 8) | rx[0]) * mag_scale_factor);
    data[1] = ((int16_t)(((uint16_t)rx[3] << 8) | rx[2]) * mag_scale_factor);
    data[2] = ((int16_t)(((uint16_t)rx[5] << 8) | rx[4]) * mag_scale_factor);

}
