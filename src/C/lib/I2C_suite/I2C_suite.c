#include "I2C_suite.h"

uint8_t I2C_read(uint8_t slaveAddr, uint8_t reg){
    uint8_t val;
    HAL_I2C_Mem_Read(&hi2c1, slaveAddr, reg, I2C_MEMADD_SIZE_8BIT, &val, 1, HAL_MAX_DELAY);
    return val;
}
void I2C_write(uint8_t slaveAddr, uint8_t reg, uint8_t val){

    HAL_I2C_Mem_Write(&hi2c1, slaveAddr, reg, I2C_MEMADD_SIZE_8BIT, &val, 1, HAL_MAX_DELAY);

}

