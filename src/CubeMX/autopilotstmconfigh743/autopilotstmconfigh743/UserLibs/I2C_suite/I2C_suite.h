#ifndef I2C_DRIVER_H
#define I2C_DRIVER_H

#include <stdint.h>
#include "stm32h7xx_hal.h"

#define I2C_COMM_TOUT 500
// I2C API
uint8_t I2C_read(uint8_t slaveAddr, uint8_t reg, I2C_HandleTypeDef *handle);
void I2C_write(uint8_t slaveAddr, uint8_t reg, uint8_t val, I2C_HandleTypeDef *handle);

#endif