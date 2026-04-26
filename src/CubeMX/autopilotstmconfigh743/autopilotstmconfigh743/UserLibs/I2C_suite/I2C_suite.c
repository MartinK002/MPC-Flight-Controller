#include "I2C_suite.h"

uint8_t I2C_read(uint8_t slaveAddr, uint8_t reg, I2C_HandleTypeDef *handle){
    uint8_t val;
    HAL_I2C_Mem_Read(handle, slaveAddr, reg, I2C_MEMADD_SIZE_8BIT, &val, 1, I2C_COMM_TOUT);
    return val;
}
void I2C_write(uint8_t slaveAddr, uint8_t reg, uint8_t val, I2C_HandleTypeDef *handle){

    HAL_I2C_Mem_Write(handle, slaveAddr, reg, I2C_MEMADD_SIZE_8BIT, &val, 1, I2C_COMM_TOUT);

}

