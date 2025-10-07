#ifndef I2C_DRIVER_H
#define I2C_DRIVER_H

#include <stdint.h>
#include "stm32f4xx_hal.h"
extern I2C_HandleTypeDef hi2c1;

#define I2C_COMM_TOUT 500
// I2C API
uint8_t I2C_read(uint8_t slaveAddr,uint8_t reg);
void I2C_write(uint8_t slaveAddr, uint8_t reg, uint8_t data);

#endif