#ifndef BMP_DRIVER_H
#define BMP_DRIVER_H

#include <stdint.h>
#include <stdbool.h>
//#include "stm32h7xx_hal.h"
#include "I2C_suite.h"

// Struct for defining comp params 
typedef struct BMPCalibStruct{
    float par_t1;
    float par_t2;
    float par_t3;

    float par_p1;
    float par_p2;
    float par_p3;
    float par_p4;
    float par_p5;
    float par_p6;
    float par_p7;
    float par_p8;
    float par_p9;
    float par_p10;
    float par_p11;

    float t_lin;
} BMPCalibData_t;


typedef enum
{
    BMP_OK,
    BMP_NOT_OK
} BMP_status_t;

#define BMP_I2C_COMM_TOUT 500
#define BMP_SLAVE_ADDR (0x77 << 1)
#define BMP_PRES_DATA 0x04
#define BMP_TEMP_DATA 0x07
#define BMP_CALIB 0x31
#define BMP_CHIP_ID 0x60

BMP_status_t BMP390_initialize();
uint32_t BMP390_read_pres_int();
uint32_t BMP390_read_temp_int();

float BMP390_read_pres();
void BMP390_get_calib_params();






#endif
