#include "ICM_suite.h"
#include <main.h>
#include "pin_definitions.h"
#include "SPI_suite.h"
extern SPI_HandleTypeDef hspi1;

static float gyro_scale_factor = 1.0f;  // private to this file
static float accel_scale_factor = 1.0f;

uint8_t ICM_initialize(uint8_t gyroScale, uint8_t accelScale) {

    switch (gyroScale) {
        case ICM_GYRO_SCALE_250:  gyro_scale_factor = 131.0f; break;
        case ICM_GYRO_SCALE_500:  gyro_scale_factor = 65.5f;  break;
        case ICM_GYRO_SCALE_1000: gyro_scale_factor = 32.8f;  break;
        case ICM_GYRO_SCALE_2000: gyro_scale_factor = 16.4f;  break;
    }

    switch (accelScale) {
        case ICM_ACCEL_SCALE_2:  accel_scale_factor = 16384.0f; break;
        case ICM_ACCEL_SCALE_4:  accel_scale_factor = 8192.0f;  break;
        case ICM_ACCEL_SCALE_8:  accel_scale_factor = 4096.0f;  break;
        case ICM_ACCEL_SCALE_16: accel_scale_factor = 2048.0f;  break;
    }

    // ICM20948 setup sequence
    // Step 1: Reset module
    // Step 1.1: Go to bank 0
    SPI_write(ICM_REG_BANK_SEL, ICM_BANK_0);
    HAL_Delay(5);
    // Step 1.2: Reset device
    uint8_t temp = SPI_read(ICM_PWR_MGMT_1);
    temp |= 0x80;
    SPI_write(ICM_PWR_MGMT_1, temp);    // set device reset bit to 1
    HAL_Delay(5);
    
    // Step 2: Wake device
    temp = 0x01;
    SPI_write(ICM_PWR_MGMT_1, temp);    // wiper 6th bit (sleep mode deactivated)
    HAL_Delay(5);

    // Step 3: Select clock
    temp = 0x01;
    SPI_write(ICM_PWR_MGMT_1, temp);   // this sets the 1st bit to 1, which corresponds to setting 1 for best clock source
    HAL_Delay(5);

    // Step 4: Set interface to SPI only
    temp = 0x10;
    SPI_write(ICM_USER_CTRL, temp);    // Reset I2C Slave module and put the serial interface in SPI mode only
    HAL_Delay(5);

    // Step 5: Disable gyro low pass filter
    // Step 5.1: Switch to bank 2
    SPI_write(ICM_REG_BANK_SEL, ICM_BANK_2);
    HAL_Delay(5);
    // Step 5.2: Set bypass of LPF by writing 0x00
    temp = 0x00;
    SPI_write(ICM_GYRO_CONFIG_1, temp);     // sets GYRO_FCHOICE to 0, enabling LPF bypass
    HAL_Delay(5);

    // Step 6: Set gyro scale
    SPI_write(ICM_GYRO_CONFIG_1, ICM_GYRO_SCALE_250);
    HAL_Delay(5);

    // Step 7: Disable accel low pass filter
    temp = 0x00;
    SPI_write(ICM_ACCEL_CONFIG, temp);
    HAL_Delay(5);

    // Step 8: Set accel full scale
    SPI_write(ICM_ACCEL_CONFIG, ICM_ACCEL_SCALE_2);
    HAL_Delay(5);

    // Step 9: Return to bank 0
    SPI_write(ICM_REG_BANK_SEL, ICM_BANK_0);
    HAL_Delay(5);

    // Step 10: set bypass mode enabled
    temp = 0x02;
    SPI_write(ICM_INT_PIN_CONFIG, temp);

    uint8_t status = SPI_read(ICM_WHO_AM_I);
    HAL_Delay(100);

    return status;
}

float ICM_read_gyro(uint8_t axis){
    int8_t high = SPI_read(axis);
    int8_t low = SPI_read(axis + 1);
    
    int16_t rawReading = (int16_t)((high << 8) | low);
    float realReading = ((float)rawReading)/gyro_scale_factor;
    return realReading;
}

float ICM_read_accel(uint8_t axis){
    uint8_t high = SPI_read(axis);
    uint8_t low = SPI_read(axis + 1);
    
    int16_t rawReading = (int16_t)((high << 8) | low);
    float realReading = ((float)rawReading)/accel_scale_factor;
    return realReading;
}

void ICM_read_accel_gyro(volatile float data[6]) {
    const uint8_t startReg = ICM_ACCEL_XOUT_H | 0x80; // MSB=1 for SPI read
    uint8_t tx[13];  // first byte is reg, rest are dummy bytes for reading
    uint8_t rx[13];

    tx[0] = startReg;
    for (int i = 1; i < 13; i++) tx[i] = 0x00;

    HAL_GPIO_WritePin(GPIOA, IMU_CS, GPIO_PIN_RESET);  // CS low
    HAL_SPI_TransmitReceive(&hspi1, tx, rx, 13, HAL_MAX_DELAY);
    HAL_GPIO_WritePin(GPIOA, IMU_CS, GPIO_PIN_SET);    // CS high

    // rx[1..12] now contains 12 bytes: gyro X/Y/Z and accel X/Y/Z
    for (int i = 0; i < 6; i++) {
        int16_t raw = (int16_t)((rx[2*i + 1] << 8) | rx[2*i + 2]);
        data[i] = (i < 3) ? raw / gyro_scale_factor : raw / accel_scale_factor;
    }
}

void ICM_read_accel_gyro_int(int16_t data[6]) {
    const uint8_t startReg = ICM_ACCEL_XOUT_H | 0x80; // MSB=1 for SPI read
    uint8_t tx[13];  // first byte is reg, rest are dummy bytes for reading
    uint8_t rx[13];

    tx[0] = startReg;
    for (int i = 1; i < 13; i++) tx[i] = 0x00;

    HAL_GPIO_WritePin(GPIOA, IMU_CS, GPIO_PIN_RESET);  // CS low
    HAL_SPI_TransmitReceive(&hspi1, tx, rx, 13, HAL_MAX_DELAY);
    HAL_GPIO_WritePin(GPIOA, IMU_CS, GPIO_PIN_SET);    // CS high

    // rx[1..12] now contains 12 bytes: gyro X/Y/Z and accel X/Y/Z
    for (int i = 0; i < 6; i++) {
        data[i] = (int16_t)((rx[2*i + 1] << 8) | rx[2*i + 2]);
    }
}

bool ICM_read_mag(float data[3], uint8_t status[2]) {
    const uint8_t startReg = ICM_MAG_DATA_START_REG | 0x80; // MSB=1 for SPI read
    // we are reading 8 bytes of info, 1st byte is status1, 2nd - 7th is magnetometer data, 8th is status2
    uint8_t tx[9] = {0};  // first byte is reg, rest are dummy bytes for reading
    uint8_t rx[9] = {0};

    tx[0] = startReg;

    HAL_GPIO_WritePin(GPIOA, IMU_CS, GPIO_PIN_RESET);  // CS low
    HAL_SPI_TransmitReceive(&hspi1, tx, rx, 9, HAL_MAX_DELAY);
    HAL_GPIO_WritePin(GPIOA, IMU_CS, GPIO_PIN_SET);    // CS high

    // 
    status[0] = rx[1];
    status[1] = rx[8];

    if(!(status[0] & 0x01)) return false; // data ready check

    if((status[1] & 0x08) != 0x08){ // HOFL check
        int16_t rawX = (int16_t)((rx[3] << 8) | rx[2]);
        int16_t rawY = (int16_t)((rx[5] << 8) | rx[4]); 
        int16_t rawZ = (int16_t)((rx[7] << 8) | rx[6]);
        data[0] = rawX * 0.1499f;
        data[1] = rawY * 0.1499f;
        data[2] = rawZ * 0.1499f;
        return true;
    }
    else {  // dont update data if overflow
        return false;
    }
}

bool ICM_read_mag_int(int16_t data[3], uint8_t status[2]) {
    const uint8_t startReg = ICM_MAG_DATA_START_REG | 0x80; // MSB=1 for SPI read
    // we are reading 8 bytes of info, 1st byte is status1, 2nd - 7th is magnetometer data, 8th is status2
    uint8_t tx[9] = {0};  // first byte is reg, rest are dummy bytes for reading
    uint8_t rx[9] = {0};

    tx[0] = startReg;

    HAL_GPIO_WritePin(GPIOA, IMU_CS, GPIO_PIN_RESET);  // CS low
    HAL_SPI_TransmitReceive(&hspi1, tx, rx, 9, HAL_MAX_DELAY);
    HAL_GPIO_WritePin(GPIOA, IMU_CS, GPIO_PIN_SET);    // CS high

    // 
    status[0] = rx[1];
    status[1] = rx[8];

    if(!(status[0] & 0x01)) return false; // data ready check

    if((status[1] & 0x08) != 0x08){ // HOFL check
        int16_t rawX = (int16_t)((rx[3] << 8) | rx[2]);
        int16_t rawY = (int16_t)((rx[5] << 8) | rx[4]); 
        int16_t rawZ = (int16_t)((rx[7] << 8) | rx[6]);
        data[0] = rawX;
        data[1] = rawY;
        data[2] = rawZ;
        return true;
    }
    else {  // dont update data if overflow
        return false;
    }

}