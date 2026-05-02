#include "ICM_suite.h"

extern SPI_HandleTypeDef hspi1;

static float gyro_scale_factor = 1.0f;
static float accel_scale_factor = 1.0f;

ICM_status_t ICM_initialize(uint8_t gyroScale, uint8_t accelScale) {

    // Note: Conversion constants defined in datasheet for conversion to unit earth accelerations g = 9.81 m/s^2
    switch (gyroScale) {
        case ICM_GYRO_SCALE_250:  gyro_scale_factor = DEGREE_TO_RAD/131.0f; break;
        case ICM_GYRO_SCALE_500:  gyro_scale_factor = DEGREE_TO_RAD/65.5f;  break;
        case ICM_GYRO_SCALE_1000: gyro_scale_factor = DEGREE_TO_RAD/32.8f;  break;
        case ICM_GYRO_SCALE_2000: gyro_scale_factor = DEGREE_TO_RAD/16.4f;  break;
    }

    switch (accelScale) {
        case ICM_ACCEL_SCALE_2:  accel_scale_factor = ACCEL_GRAV/16384.0f; break;
        case ICM_ACCEL_SCALE_4:  accel_scale_factor = ACCEL_GRAV/8192.0f;  break;
        case ICM_ACCEL_SCALE_8:  accel_scale_factor = ACCEL_GRAV/4096.0f;  break;
        case ICM_ACCEL_SCALE_16: accel_scale_factor = ACCEL_GRAV/2048.0f;  break;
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
    SPI_write(ICM_GYRO_CONFIG_1, gyroScale);
    HAL_Delay(5);

    // Step 7: Disable accel low pass filter
    temp = 0x00;
    SPI_write(ICM_ACCEL_CONFIG, temp);
    HAL_Delay(5);

    // Step 8: Set accel full scale
    SPI_write(ICM_ACCEL_CONFIG, accelScale);
    HAL_Delay(5);


    // mag setup starts here
    // Note: for I2C master, it is necessary to OR with 0x80, i.e. MSB of relevant registers
    // Align ODR
    SPI_write(ICM_ODR_ALIGN_EN, 1);
    HAL_Delay(5);

    // Go to bank 0
    SPI_write(ICM_REG_BANK_SEL, ICM_BANK_0);
    HAL_Delay(5);

    // Reset I2C master
    temp = SPI_read(ICM_USER_CTRL);
    temp |= (1 << 1);
    SPI_write(ICM_USER_CTRL, temp);
    HAL_Delay(100);

    // Enable I2C master
    temp = SPI_read(ICM_USER_CTRL);
    temp |= (1 << 5);
    SPI_write(ICM_USER_CTRL, temp);
    HAL_Delay(10);

    // go to bank 3
    SPI_write(ICM_REG_BANK_SEL, ICM_BANK_3);
    HAL_Delay(5);

    // set internal i2c freq to 400kHz (setting 7 in I2C_MST_CTRL register)
    SPI_write(ICM_I2C_MST_CTRL, 0x07);
    HAL_Delay(10);

    // Bank 0
    SPI_write(ICM_REG_BANK_SEL, ICM_BANK_0);
    HAL_Delay(5);

    // set master to duty cycle mode
    SPI_write(ICM_LP_CONFIG, (1 << 6)); // i2c master in duty cycle mode (set 6th bit of register to 1)
    HAL_Delay(10);

    // Bank 3
    SPI_write(ICM_REG_BANK_SEL, ICM_BANK_3);
    HAL_Delay(5);

    // set master ODR to 137 Hz (master will poll 137 times per second)
    SPI_write(ICM_I2C_ODR_CONFIG, 0x03); // 1.1kHz/(1+2^3) is sample rate of polling, hence 0x03
    HAL_Delay(10);

    // Reset magnetometer
    SPI_write(ICM_I2C_SLV0_ADDR, ICM_MAG_SLAVE_ADDR);
    SPI_write(ICM_I2C_SLV0_REG, ICM_MAG_CTRL3);
    SPI_write(ICM_I2C_SLV0_D0, 0x01);   // set the reset bit in the mag control 3 reg
    SPI_write(ICM_I2C_SLV0_CTRL, 0x80 | 0x01); // or with 0x80 to execute write, 0x01 symbolizes one byte of transfer
    HAL_Delay(50);

    // Power up mag and place in continuous mode 4 (100Hz update rate)
    SPI_write(ICM_I2C_SLV0_ADDR, ICM_MAG_SLAVE_ADDR);
    SPI_write(ICM_I2C_SLV0_REG, ICM_MAG_CTRL2);
    SPI_write(ICM_I2C_SLV0_D0, (1 << 3));
    SPI_write(ICM_I2C_SLV0_CTRL, 0x80 | 0x01); // or with 0x80 to execute write, 0x01 symbolizes one byte of transfer
    HAL_Delay(50);

    // Initiate I2C transaction between master and mag, it should repeat at 137Hz
    SPI_write(ICM_I2C_SLV0_ADDR, ICM_MAG_SLAVE_ADDR | 0x80); // OR slave address with 0x80 to indicate to I2C master transaction is a read
    SPI_write(ICM_I2C_SLV0_REG, ICM_MAG_DATA_OUT_START_REG); 
    SPI_write(ICM_I2C_SLV0_CTRL, 0x80 | 9); // or with 0x80 to execute write, 9 addresses to be burst-read (0x10 through 0x18 in AK09916 internal registers)
    HAL_Delay(100);

    // Bank 0 to be able to read data
    SPI_write(ICM_REG_BANK_SEL, ICM_BANK_0);
    HAL_Delay(5);

    // Whoami for comms test
    uint8_t status = SPI_read(ICM_WHO_AM_I);

    HAL_Delay(100);

    if(status == ICM_WHOAMI_VALUE)
        return ICM_OK;
    else
        return ICM_NOT_OK;
}

void ICM_read_mag(float data[3]){

    // Note: AK09916 mag register map lists Status 1 (0x10), mag data (0x11 - 0x16), Status 2 (0x18).
    //       Address 0x17 is unused, but must be read as if it exists when burst reading with SPI.
    //       Care must be taken to ensure 0x17 address does not get incorporated into any valid data!

    const uint8_t startReg =  ICM_MAG_DATA_READ_REG | 0x80;
    uint8_t tx[10];
    uint8_t rx[10];

    tx[0] = startReg;

    HAL_GPIO_WritePin(IMU_CS_PORT, IMU_CS, GPIO_PIN_RESET);  // CS low
    HAL_SPI_TransmitReceive(&hspi1, tx, rx, 10, ICM_SPI_COMM_TOUT);
    HAL_GPIO_WritePin(IMU_CS_PORT, IMU_CS, GPIO_PIN_SET);    // CS high

    uint8_t status1 = rx[1]; //10
    uint8_t status2 = rx[9]; //18

    int16_t rawX = (int16_t)((rx[3] << 8) | rx[2]); //12 11
    int16_t rawY = (int16_t)((rx[5] << 8) | rx[4]); //14 13
    int16_t rawZ = (int16_t)((rx[7] << 8) | rx[6]); //16 15

    data[0] = rawX * ICM_MAG_CONVERSION_CONSTANT;
    data[1] = rawY * ICM_MAG_CONVERSION_CONSTANT;
    data[2] = rawZ * ICM_MAG_CONVERSION_CONSTANT;

}

float ICM_read_gyro(uint8_t axis){
    int8_t high = SPI_read(axis);
    int8_t low = SPI_read(axis + 1);
    
    int16_t rawReading = (int16_t)((high << 8) | low);
    float realReading = ((float)rawReading)*gyro_scale_factor;
    return realReading;
}

float ICM_read_accel(uint8_t axis){
    uint8_t high = SPI_read(axis);
    uint8_t low = SPI_read(axis + 1);
    
    int16_t rawReading = (int16_t)((high << 8) | low);
    float realReading = ((float)rawReading)*accel_scale_factor;
    return realReading;
}

void ICM_read_accel_gyro(float data[6]) {
    const uint8_t startReg = ICM_ACCEL_XOUT_H | 0x80; // MSB=1 for SPI read
    uint8_t tx[13];  // first byte is reg, rest are dummy bytes for reading
    uint8_t rx[13];

    tx[0] = startReg;
    for (int i = 1; i < 13; i++) tx[i] = 0x00;

    HAL_GPIO_WritePin(IMU_CS_PORT, IMU_CS, GPIO_PIN_RESET);  // CS low
    HAL_SPI_TransmitReceive(&hspi1, tx, rx, 13, ICM_SPI_COMM_TOUT);
    HAL_GPIO_WritePin(IMU_CS_PORT, IMU_CS, GPIO_PIN_SET);    // CS high

    for (int i = 0; i < 6; i++) {
        int16_t raw = (int16_t)(((uint16_t)rx[2*i + 1] << 8) | rx[2*i + 2]);
        data[i] = (i < 3) ? raw * accel_scale_factor : raw * gyro_scale_factor;
    }

    // switch data to FRD frame
    data[1] = -data[1];
    data[2] = -data[2];
    data[4] = -data[4];
    data[5] = -data[5];
}

void ICM_read_accel_gyro_int(int16_t data[6]) {
    const uint8_t startReg = ICM_ACCEL_XOUT_H | 0x80; // MSB=1 for SPI read
    uint8_t tx[13];  // first byte is reg, rest are dummy bytes for reading
    uint8_t rx[13];

    tx[0] = startReg;
    for (int i = 1; i < 13; i++) tx[i] = 0x00;

    HAL_GPIO_WritePin(IMU_CS_PORT, IMU_CS, GPIO_PIN_RESET);  // CS low
    HAL_SPI_TransmitReceive(&hspi1, tx, rx, 13, ICM_SPI_COMM_TOUT);
    HAL_GPIO_WritePin(IMU_CS_PORT, IMU_CS, GPIO_PIN_SET);    // CS high

    // rx[1..12] now contains 12 bytes: gyro X/Y/Z and accel X/Y/Z
    for (int i = 0; i < 6; i++) {
        data[i] = (int16_t)((rx[2*i + 1] << 8) | rx[2*i + 2]);
    }
}
