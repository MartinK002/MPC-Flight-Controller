#include "BMP390_suite.h"

extern I2C_HandleTypeDef hi2c4;

static I2C_HandleTypeDef *bmp_i2c = &hi2c4;

BMPCalibData_t BMPCalibData;

// BMP390 initialization function
BMP_status_t BMP390_initialize(){

    // Note: Values being written to regs according to datasheet, pages 31 - 39
    uint8_t temp = 0;
    // Get chip id
    uint8_t whoami = I2C_read(BMP_SLAVE_ADDR, 0x00, bmp_i2c);
    if(whoami != BMP_CHIP_ID)
        return BMP_NOT_OK;

    // Power on to normal mode, start pressure and temp sensor
    temp = (1 << 4) | (1 << 5) | (1 << 1) | 1;
    I2C_write(BMP_SLAVE_ADDR, 0x1B, temp, bmp_i2c);

    // Set oversampling to standard
    temp = 0x00; // standard resolution oversampling x4 and tmep oversampling x1
    I2C_write(BMP_SLAVE_ADDR, 0x1C, temp, bmp_i2c);

    // Set ODR to max 200Hz
    temp = 0x00;
    I2C_write(BMP_SLAVE_ADDR, 0x1D, temp, bmp_i2c);

    // bypass IIR filter
    temp = 0x00;
    I2C_write(BMP_SLAVE_ADDR, 0x1F, temp, bmp_i2c);

    HAL_Delay(100);

    // get calib params for sensor from memory
    BMP390_get_calib_params();

    return BMP_OK;
}


// read raw uncompensated pressure
uint32_t BMP390_read_pres_int(){
    
    uint8_t buf[3];
    HAL_I2C_Mem_Read(bmp_i2c, BMP_SLAVE_ADDR, BMP_PRES_DATA, I2C_MEMADD_SIZE_8BIT, buf, 3, BMP_I2C_COMM_TOUT);
    uint32_t raw = ((uint32_t)buf[2] << 16) | ((uint32_t)buf[1] << 8) | (uint32_t)buf[0];
    return raw;
}


// read raw uncompensated temp
uint32_t BMP390_read_temp_int(){
    
    uint8_t buf[3];
    HAL_I2C_Mem_Read(bmp_i2c, BMP_SLAVE_ADDR, BMP_TEMP_DATA, I2C_MEMADD_SIZE_8BIT, buf, 3, BMP_I2C_COMM_TOUT);
    uint32_t raw = ((uint32_t)buf[2] << 16) | ((uint32_t)buf[1] << 8) | (uint32_t)buf[0];
    return raw;
}


// apply bosch compensation formula to raw temp readings, page 55 of datasheet
static float BMP390_compensate_temperature(uint32_t uncomp_temp, struct BMPCalibStruct *calib) {
    float partial_data1, partial_data2;
    partial_data1 = (float)uncomp_temp - calib->par_t1;
    partial_data2 = partial_data1 * calib->par_t2;
    calib->t_lin = partial_data2 + partial_data1 * partial_data1 * calib->par_t3; // store t_lin in struct
    return calib->t_lin; // linearized temperature in degC
}


// apply bosch compensation formula to raw press readings, page 56 of datasheet
static float BMP390_compensate_pressure(uint32_t uncomp_press, struct BMPCalibStruct *calib) {
    float partial_data1, partial_data2, partial_data3, partial_data4;
    float partial_out1, partial_out2;
    float comp_press;

    // temp-dependent offset
    partial_data1 = calib->par_p6 * calib->t_lin;
    partial_data2 = calib->par_p7 * (calib->t_lin * calib->t_lin);
    partial_data3 = calib->par_p8 * (calib->t_lin * calib->t_lin * calib->t_lin);
    partial_out1 = calib->par_p5 + partial_data1 + partial_data2 + partial_data3;

    // linear scaling
    partial_data1 = calib->par_p2 * calib->t_lin;
    partial_data2 = calib->par_p3 * (calib->t_lin * calib->t_lin);
    partial_data3 = calib->par_p4 * (calib->t_lin * calib->t_lin * calib->t_lin);
    partial_out2 = (float)uncomp_press * (calib->par_p1 + partial_data1 + partial_data2 + partial_data3);

    // nonlinear corrections
    partial_data1 = (float)uncomp_press * (float)uncomp_press;
    partial_data2 = calib->par_p9 + calib->par_p10 * calib->t_lin;
    partial_data3 = partial_data1 * partial_data2;
    partial_data4 = partial_data3 + ((float)uncomp_press * (float)uncomp_press * (float)uncomp_press) * calib->par_p11;

    comp_press = partial_out1 + partial_out2 + partial_data4;
    return comp_press;
}


// get compensated pressure reading
float BMP390_read_pres(){

    uint32_t temp = BMP390_read_temp_int();
    BMP390_compensate_temperature(temp, &BMPCalibData);
    uint32_t press = BMP390_read_pres_int();
    float comp_press = BMP390_compensate_pressure(press, &BMPCalibData);

    return comp_press;

}


// get sensor specific calib params for memory
void BMP390_get_calib_params(){

    uint8_t buf[21];
    // Read calib parameter registers
    HAL_I2C_Mem_Read(bmp_i2c, BMP_SLAVE_ADDR, BMP_CALIB, I2C_MEMADD_SIZE_8BIT, buf, 21, BMP_I2C_COMM_TOUT);

    // get all NVM_PARs and combine as described in datasheet, taking care to match signed/unsigned datatype
    uint16_t NVM_PAR_T1 = (buf[1] << 8) | buf[0];
    uint16_t NVM_PAR_T2 = (buf[3] << 8) | buf[2];
    int8_t NVM_PAR_T3 = (int8_t)buf[4];
    int16_t NVM_PAR_P1 = (int16_t)((buf[6] << 8) | buf[5]);
    int16_t NVM_PAR_P2 = (int16_t)((buf[8] << 8) | buf[7]);
    int8_t NVM_PAR_P3 = (int8_t)buf[9];
    int8_t NVM_PAR_P4 = (int8_t)buf[10];
    uint16_t NVM_PAR_P5 = (buf[12] << 8) | buf[11];
    uint16_t NVM_PAR_P6 = (buf[14] << 8) | buf[13];
    int8_t NVM_PAR_P7 = (int8_t)buf[15];
    int8_t NVM_PAR_P8 = (int8_t)buf[16];
    int16_t NVM_PAR_P9 = (int16_t)((buf[18] << 8) | buf[17]);
    int8_t NVM_PAR_P10 = (int8_t)buf[19];
    int8_t NVM_PAR_P11 = (int8_t)buf[20];

    // Pack to struct (magic numbers are powers of 2, page 55 of datasheet)
    BMPCalibData.par_t1 = (float)NVM_PAR_T1 / 0.00390625;
    BMPCalibData.par_t2 = (float)NVM_PAR_T2 / 1073741824;
    BMPCalibData.par_t3 = (float)NVM_PAR_T3 / 2.8147498E14;

    BMPCalibData.par_p1 = (float)(NVM_PAR_P1 - 16384) / 1048576;
    BMPCalibData.par_p2 = (float)(NVM_PAR_P2 - 16384) / 536870912;
    BMPCalibData.par_p3 = (float)NVM_PAR_P3 / 4294967296;
    BMPCalibData.par_p4 = (float)NVM_PAR_P4 / 137438953472;
    BMPCalibData.par_p5 = (float)NVM_PAR_P5 / 0.125;
    BMPCalibData.par_p6 = (float)NVM_PAR_P6 / 64;
    BMPCalibData.par_p7 = (float)NVM_PAR_P7 / 256;
    BMPCalibData.par_p8 = (float)NVM_PAR_P8 / 32768;
    BMPCalibData.par_p9 = (float)NVM_PAR_P9 / 2.8147498E14 ;
    BMPCalibData.par_p10 = (float)NVM_PAR_P10 / 2.8147498E14;
    BMPCalibData.par_p11 = (float)NVM_PAR_P11 / 3.6893488E19;

}
