#include "system_tasks.h"


void system_init(void)
{
    uint8_t whoamiICM = ICM_initialize(ICM_GYRO_SCALE_250, ICM_ACCEL_SCALE_4);
    uint8_t whoamiBMP = BMP390_initialize();

    bool GPSFixed = false;
    while(!GPSFixed)
    {
        gps_process_pairing();


        GPSFixed = true;

    }


    

}