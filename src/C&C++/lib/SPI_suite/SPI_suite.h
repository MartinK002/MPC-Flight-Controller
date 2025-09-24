#ifndef SPI_DRIVER_H
#define SPI_DRIVER_H

#include <stdint.h>
#include "stm32f4xx_hal.h"

// SPI API
uint8_t SPI_read(uint8_t reg);
void SPI_write(uint8_t reg, uint8_t data);

#endif