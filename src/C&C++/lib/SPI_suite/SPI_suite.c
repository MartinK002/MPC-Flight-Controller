#include <main.h>
#include "pin_definitions.h"
#include "SPI_suite.h"
extern SPI_HandleTypeDef hspi1;

uint8_t SPI_read(uint8_t reg){
  uint8_t tx = reg | 0x80;  // set MSB to 1 for read
  uint8_t rx = 0;

  HAL_GPIO_WritePin(IMU_CS_PORT, IMU_CS, GPIO_PIN_RESET); // set CS low
  HAL_SPI_Transmit(&hspi1, &tx, 1, HAL_MAX_DELAY);  // send reg addr
  HAL_SPI_Receive(&hspi1, &rx, 1, HAL_MAX_DELAY);   // read data
  HAL_GPIO_WritePin(IMU_CS_PORT, IMU_CS, GPIO_PIN_SET);   // set CS back to high

  return rx;
}

void SPI_write(uint8_t reg, uint8_t data){

  uint8_t tx[2];
  tx[0] = reg & 0x7F; // set MSB to 0 for write
  tx[1] = data;
  
  HAL_GPIO_WritePin(IMU_CS_PORT, IMU_CS, GPIO_PIN_RESET); // set CS low
  HAL_SPI_Transmit(&hspi1, tx, 2, HAL_MAX_DELAY);   // send [reg, data]
  HAL_GPIO_WritePin(IMU_CS_PORT, IMU_CS, GPIO_PIN_SET);   // set CS high

}