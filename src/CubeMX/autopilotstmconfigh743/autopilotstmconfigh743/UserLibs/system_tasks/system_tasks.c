#include "system_tasks.h"

// misc functions
static void form_quat_from_basis(float r[3],
								 float u[3],
								 float f[3],
								 float q[4]);

static void form_initial_orientation(float *q);

static void apply_state_vector_configuration(float *posNED,
											 float *velNED,
											 float *q,
											 float barometerBiasVal);

static void apply_root_cov_configuration(float *R_GPS);

QueueHandle_t imu_queue  = NULL;
QueueHandle_t baro_queue = NULL;
QueueHandle_t gps_queue  = NULL;
QueueHandle_t mag_queue  = NULL;
QueueHandle_t ekf_queue  = NULL;
QueueHandle_t mah_queue = NULL;
QueueHandle_t nav_queue = NULL;

SemaphoreHandle_t telem_semaphore = NULL;
SemaphoreHandle_t ekf_semaphore = NULL;
SemaphoreHandle_t errorHandler_semaphore = NULL;
SemaphoreHandle_t mah_semaphore = NULL;

SemaphoreHandle_t spi_mutex  = NULL;
SemaphoreHandle_t i2c1_mutex = NULL;
SemaphoreHandle_t i2c2_mutex = NULL;
SemaphoreHandle_t cdc_mutex = NULL;

static bool rtosRunning = false;

// debug vars
uint32_t IMUcnt, BMPcnt, magcnt, gpscnt;
uint32_t IMUStackData, magStackData, BMPStackData, gpsStackData, USBStackData, USBMinStackData = UINT32_MAX;
uint32_t EKFStackData;

static uint8_t checksum(uint8_t *data, uint8_t len) 
{
    uint8_t sum = 0;
    for(uint8_t i = 0; i < len; i++) {
        sum += data[i];
    }
    return sum;
}

static void send_diag_msg(diag_msg_id msgID, uint8_t *payload, uint8_t numBytes)
{
    diag_msg_t msg;
    msg.sof = DIAG_SOF;
    msg.id  = (uint8_t)msgID;
    msg.len = numBytes;
    memcpy(msg.payload, payload, numBytes);
    msg.crc = checksum(&msg.id, sizeof(msg.id) + sizeof(msg.len) + numBytes);

    // build a compact transmit buffer: sof + id + len + payload(numBytes) + crc
    uint8_t tx[3 + numBytes + 1];
    tx[0] = msg.sof;
    tx[1] = msg.id;
    tx[2] = msg.len;
    memcpy(&tx[3], msg.payload, numBytes);
    tx[3 + numBytes] = msg.crc;

    if(rtosRunning)
    {
        xSemaphoreTake(cdc_mutex, portMAX_DELAY);
        CDC_Transmit_FS(tx, sizeof(tx));
        xSemaphoreGive(cdc_mutex);
    }
    else
    {
        CDC_Transmit_FS(tx, sizeof(tx));
    }
}



void task_init(void *args)
{

    imu_queue  = xQueueCreate(1, sizeof(imu_measurement_t));
    baro_queue = xQueueCreate(1, sizeof(baro_measurement_t));
    gps_queue  = xQueueCreate(1, sizeof(gps_measurement_t));
    mag_queue  = xQueueCreate(1, sizeof(mag_measurement_t));
    //ekf_queue  = xQueueCreate(1, sizeof(ekf_debug_t));
    //mah_queue  = xQueueCreate(1, sizeof(mah_debug_t));
    nav_queue  = xQueueCreate(1, sizeof(nav_debug_t));
    
    telem_semaphore = xSemaphoreCreateBinary();
    ekf_semaphore = xSemaphoreCreateBinary();
    errorHandler_semaphore = xSemaphoreCreateBinary();
    mah_semaphore = xSemaphoreCreateBinary();

    spi_mutex  = xSemaphoreCreateMutex();
    i2c1_mutex = xSemaphoreCreateMutex();
    i2c2_mutex = xSemaphoreCreateMutex();
    cdc_mutex = xSemaphoreCreateMutex();


    // verify SPI connection to ICM and apply config
    uint8_t payload;
#if IMU_EN == 1
    ICM_status_t ICMStatus = ICM_initialize(ICM_GYRO_SCALE_250, ICM_ACCEL_SCALE_4);
    payload = (uint8_t)ICMStatus;
    send_diag_msg(ICMDiag, &payload, sizeof(payload));
#endif

    // verify I2C connection to BMP and apply config
#if BMP_EN == 1
    BMP_status_t BMPStatus = BMP390_initialize();
    payload = (uint8_t)BMPStatus;
    send_diag_msg(BMPDiag, &payload, sizeof(payload));
#endif

    // verify I2C connection to mag and apply config
#if MAG_EN == 1
    mag_status_t magStatus = LIS3MDL_init(MAG_ODR_80, MAG_SCALE_4G);
    payload = (uint8_t)magStatus;
    send_diag_msg(magDiag, &payload, sizeof(payload));
#endif

	float q[4] = {1, 0, 0, 0};
	form_initial_orientation(q);

	mah_set_quat(q);

    // wait for GPS fix to be acquired
#if GPS_EN == 1
    float posNED[3] = {0};
    float velNED[3] = {0};
    float R_GPS[12] = {0};
    gps_epoch_t gpsEpoch;
    gps_cov_status covStatus;
    gps_pvt_status pvtStatus;
    uint16_t cnt = 0;
    while(1)
    {
        // pair nav and cov messages into staging container
        gps_process_pairing();
        if(gps_get_epoch(&gpsEpoch)) // get current epoch from staging container if present and verify fix,
        {                            // repeat until fix acquired
            pvtStatus = gps_get_nav_data(&gpsEpoch.nav, posNED, velNED);

            if(pvtStatus != GPS_PVT_BAD_SOL_NO_FIX)
            {
                payload = (uint8_t)pvtStatus;
                send_diag_msg(GPSDiag, &payload, sizeof(payload));
                covStatus = gps_get_cov_matrix_from_nav_cov(&gpsEpoch.cov, R_GPS);
                if(covStatus != GPS_COV_OK)
                {
                	covStatus = gps_get_cov_matrix_from_nav_pvt(&gpsEpoch.nav, &gpsEpoch.cov, R_GPS);

                }
                cnt++;
                if(cnt >= 40)
                	break;
            }
            else
                HAL_Delay(1000);
        }
        else
            HAL_Delay(100);
    }

    //nav_filt_set_pos_vel(posNED, velNED);

    // after 5s of healthy lock, get better data
//    osDelay(pdMS_TO_TICKS(10000));
//    while(1)
//        {
//            gps_process_pairing();
//            if(gps_get_epoch(&gpsEpoch))
//            {
//                gps_pvt_status pvtStatus = gps_get_nav_data(&gpsEpoch.nav, posNED, velNED);
//
//                if(pvtStatus != GPS_PVT_BAD_SOL_NO_FIX)
//                {
//                    payload = (uint8_t)pvtStatus;
//                    send_diag_msg(GPSDiag, &payload, sizeof(payload));
//                    gps_cov_status covStatus = gps_get_cov_matrix_from_nav_cov(&gpsEpoch.cov, R_GPS);
//                    if(covStatus != GPS_COV_OK)
//                    	covStatus = gps_get_cov_matrix_from_nav_pvt(&gpsEpoch.nav, &gpsEpoch.cov, R_GPS);
//
//                    break;
//                }
//                else
//                    HAL_Delay(1000);
//            }
//            else
//                HAL_Delay(100);
//        }

    // calculate static measurement inaccuracy of barometer sensor
//    float hMSL = (float)(gpsEpoch.nav.hMSL) / 1000;
//    float sensorPress = BMP390_read_pres();
//    float barometerBiasVal = sensorPress -
//    		PRESS_ASL * powf((1.0f - TEMP_LAPSE/T0 * (hMSL)), (ACCEL_DUE_GRAV/(GAS_CONST*TEMP_LAPSE)));
//    set_gps_origin_height(hMSL);
    //float barometerBiasVal = 0.0f;

    // inizialize EKF states and root covariance matrix

//    apply_state_vector_configuration(posNED, velNED, q, barometerBiasVal);
//
//    apply_root_cov_configuration(R_GPS);

#endif



        // task attributes
    const osThreadAttr_t imu_attr = {
        .name       = "task_imu",
        .stack_size = 768,
        .priority   = osPriorityHigh
    };
    const osThreadAttr_t baro_attr = {
        .name       = "task_baro",
        .stack_size = 768,
        .priority   = osPriorityNormal
    };
    const osThreadAttr_t gps_attr = {
        .name       = "task_gps",
        .stack_size = 1024,
        .priority   = osPriorityNormal
    };
    const osThreadAttr_t mag_attr = {
        .name       = "task_mag",
        .stack_size = 768,
        .priority   = osPriorityNormal
    };
    const osThreadAttr_t telem_attr = {
        .name       = "task_telemetry",
        .stack_size = 2048,
        .priority   = osPriorityLow
    };
//    const osThreadAttr_t ekf_attr = {
//    		.name = "task_EKF",
//			.stack_size = 20000,
//			.priority = osPriorityAboveNormal
//    };
    const osThreadAttr_t mah_attr = {
    		.name = "task_mah",
			.stack_size = 4000,
			.priority = osPriorityAboveNormal
    };

    // create tasks
    osThreadNew(task_imu,       NULL, &imu_attr);
    osThreadNew(task_baro,      NULL, &baro_attr);
    osThreadNew(task_gps,       NULL, &gps_attr);
    osThreadNew(task_mag,       NULL, &mag_attr);
    osThreadNew(task_telemetry, NULL, &telem_attr);
    //osThreadNew(task_ekf,       NULL, &ekf_attr);
    osThreadNew(task_mah,       NULL, &mah_attr);

    rtosRunning = true;

    vTaskDelete(NULL);
}

void task_imu(void *args)
{
    imu_measurement_t meas;
    while(1)
    {
        xSemaphoreTake(spi_mutex, portMAX_DELAY);
        ICM_read_accel_gyro(meas.IMUMeasurements);
        xSemaphoreGive(spi_mutex);

        meas.timestamp_ms = HAL_GetTick();
        xQueueOverwrite(imu_queue, &meas);
        //xSemaphoreGive(ekf_semaphore);
        xSemaphoreGive(mah_semaphore);
        //xSemaphoreGive(telem_semaphore);

        IMUStackData = (uint32_t)uxTaskGetStackHighWaterMark(NULL);
        meas.stack = IMUStackData;

        vTaskDelay(pdMS_TO_TICKS(IMU_TASK_PERIOD));
    }
}

void task_gps(void *args)
{
    gps_measurement_t meas;
    gps_epoch_t gpsEpoch;
    gps_pvt_status pvtStatus;
    gps_cov_status covStatus;
    while(1)
    {
        gps_process_pairing();
        if(gps_get_epoch(&gpsEpoch))
        {
            pvtStatus = gps_get_nav_data(
                &gpsEpoch.nav,
                meas.posNED,
                meas.velNED
            );
            if(pvtStatus != GPS_PVT_BAD_SOL_NO_FIX)
            {
                covStatus = gps_get_cov_matrix_from_nav_cov(
                    &gpsEpoch.cov,
                    meas.cov
                );
                if(covStatus != GPS_COV_OK)
                {
                    covStatus = gps_get_cov_matrix_from_nav_pvt(
                        &gpsEpoch.nav,
                        &gpsEpoch.cov,
                        meas.cov
                    );
                }
                meas.fix_type = pvtStatus;
                meas.timestamp_ms = HAL_GetTick();
                xQueueOverwrite(gps_queue, &meas);
                xSemaphoreGive(telem_semaphore);
            }
        }

        gpsStackData = (uint32_t)uxTaskGetStackHighWaterMark(NULL);
        meas.stack = gpsStackData;

        vTaskDelay(pdMS_TO_TICKS(GPS_TASK_PERIOD));
    }
}

void task_baro(void *args)
{
    baro_measurement_t meas;
    while(1)
    {
        xSemaphoreTake(i2c1_mutex, portMAX_DELAY);
        meas.pressure = BMP390_read_pres();
        xSemaphoreGive(i2c1_mutex);

        meas.timestamp_ms = HAL_GetTick();
        xQueueOverwrite(baro_queue, &meas);
        xSemaphoreGive(telem_semaphore);

        BMPStackData = (uint32_t)uxTaskGetStackHighWaterMark(NULL);
        meas.stack = BMPStackData;

        vTaskDelay(pdMS_TO_TICKS(BMP_TASK_PERIOD));
    }
}

void task_mag(void *args)
{
    mag_measurement_t meas;
    while(1)
    {
        xSemaphoreTake(i2c2_mutex, portMAX_DELAY);
        LIS3MDL_read(meas.mag);
        xSemaphoreGive(i2c2_mutex);


        meas.timestamp_ms = HAL_GetTick();
        xQueueOverwrite(mag_queue, &meas);
        xSemaphoreGive(telem_semaphore);

        magStackData = (uint32_t)uxTaskGetStackHighWaterMark(NULL);
        meas.stack = magStackData;


        vTaskDelay(pdMS_TO_TICKS(MAG_TASK_PERIOD));
    }
}

void task_telemetry(void *args)
{
    imu_measurement_t  imu_meas;
    baro_measurement_t baro_meas;
    gps_measurement_t  gps_meas;
    mag_measurement_t mag_meas;
    ekf_debug_t ekf_debug;
    //mah_debug_t mah_debug;
    nav_debug_t nav_debug;

    while(1)
    {
        xSemaphoreTake(telem_semaphore, portMAX_DELAY);

        // send whatever is available, non blocking receives
#if IMU_MSG == 1
        if(xQueuePeek(imu_queue, &imu_meas, 0) == pdTRUE)
        {
            send_diag_msg(ICMData, (uint8_t*)&imu_meas, sizeof(imu_meas));
            //IMUcnt++;
        }
#endif
#if BMP_MSG == 1
        if(xQueuePeek(baro_queue, &baro_meas, 0) == pdTRUE)
        {
            send_diag_msg(BMPData, (uint8_t*)&baro_meas, sizeof(baro_meas));
            //BMPcnt++;
        }
#endif
#if MAG_MSG == 1
        if(xQueuePeek(mag_queue, &mag_meas, 0) == pdTRUE)
        {
            send_diag_msg(magData, (uint8_t*)&mag_meas, sizeof(mag_meas));
            //magcnt++;
        }
#endif
#if GPS_MSG == 1
        if(xQueuePeek(gps_queue, &gps_meas, 0) == pdTRUE)
        {
            send_diag_msg(GPSData, (uint8_t*)&gps_meas, sizeof(gps_meas));
            //gpscnt++;
        }
#endif
        
//        if(xQueuePeek(ekf_queue, &ekf_debug, 0) == pdTRUE)
//        {
//        	send_diag_msg(EKFDebug, (uint8_t*)&ekf_debug, sizeof(ekf_debug));
//        }

//        if(xQueuePeek(mah_queue, &mah_debug, 0) == pdTRUE)
//        {
//        	send_diag_msg(mahDebug,(uint8_t*)&mah_debug, sizeof(mah_debug));
//        }

        if(xQueuePeek(nav_queue, &nav_debug, 0) == pdTRUE)
		{
			send_diag_msg(navDebug,(uint8_t*)&nav_debug, sizeof(nav_debug));
		}

        USBStackData = (uint32_t)uxTaskGetStackHighWaterMark(NULL);
        if(USBStackData < USBMinStackData)
        	USBMinStackData = USBStackData;
        // after all sends
        vTaskDelay(pdMS_TO_TICKS(5));
    }


}

bool ekfFucked = false;
void task_ekf(void *args)
{
	EKF_status_enum ekfStatus;
	EKF_measurement_SR ekfMeasurement = {0};

	imu_measurement_t imu_meas;
	mag_measurement_t mag_meas;
	gps_measurement_t gps_meas;

	//float magReciprocal;

	ekf_debug_t ekf_debug;

	while(1)
	{
		uint32_t time0 = HAL_GetTick();
		xSemaphoreTake(ekf_semaphore, portMAX_DELAY);

		if(xQueueReceive(imu_queue, &imu_meas, 0) == pdTRUE)
		{

			ekfStatus = EKF_propagateSR(imu_meas.IMUMeasurements);


			if(xQueueReceive(gps_queue, &gps_meas, 0) == pdTRUE)
			{
				if(gps_meas.fix_type == GPS_PVT_3D_SOL)
				{
					// pos update
					ekfMeasurement.y[0] = gps_meas.posNED[0];// * magReciprocal;
					ekfMeasurement.y[1] = gps_meas.posNED[1];// * magReciprocal;
					ekfMeasurement.y[2] = gps_meas.posNED[2];// * magReciprocal;
					ekfMeasurement.R[IDX(0,0,3)] = 2.0f;
					ekfMeasurement.R[IDX(0,1,3)] = 0.0f;
					ekfMeasurement.R[IDX(1,0,3)] = 0.0f;
					ekfMeasurement.R[IDX(0,2,3)] = 0.0f;
					ekfMeasurement.R[IDX(2,0,3)] = 0.0f;
					ekfMeasurement.R[IDX(1,1,3)] = 2.0f;
					ekfMeasurement.R[IDX(1,2,3)] = 0.0f;
					ekfMeasurement.R[IDX(2,1,3)] = 0.0f;
					ekfMeasurement.R[IDX(2,2,3)] = 2.0f;
					ekfMeasurement.dim = 3;
					ekfMeasurement.measurementType = EKF_SR_MEAS_GPS_P;

					ekfStatus = EKF_innovateSR(&ekfMeasurement);

					// vel update
					ekfMeasurement.y[0] = gps_meas.velNED[0];// * magReciprocal;
					ekfMeasurement.y[1] = gps_meas.velNED[1];// * magReciprocal;
					ekfMeasurement.y[2] = gps_meas.velNED[2];// * magReciprocal;
					ekfMeasurement.R[IDX(0,0,3)] = 0.1f;
					ekfMeasurement.R[IDX(0,1,3)] = 0.0f;
					ekfMeasurement.R[IDX(1,0,3)] = 0.0f;
					ekfMeasurement.R[IDX(0,2,3)] = 0.0f;
					ekfMeasurement.R[IDX(2,0,3)] = 0.0f;
					ekfMeasurement.R[IDX(1,1,3)] = 0.1f;
					ekfMeasurement.R[IDX(1,2,3)] = 0.0f;
					ekfMeasurement.R[IDX(2,1,3)] = 0.0f;
					ekfMeasurement.R[IDX(2,2,3)] = 0.1f;
					ekfMeasurement.dim = 3;
					ekfMeasurement.measurementType = EKF_SR_MEAS_GPS_V;

					ekfStatus = EKF_innovateSR(&ekfMeasurement);
				}

				else if(gps_meas.fix_type == GPS_PVT_2D_SOL)
				{
					// pos update 2D case
					ekfMeasurement.y[0] = gps_meas.posNED[0];// * magReciprocal;
					ekfMeasurement.y[1] = gps_meas.posNED[1];// * magReciprocal;
					ekfMeasurement.y[2] = 0.0f;// * magReciprocal;
					ekfMeasurement.R[IDX(0,0,3)] = 0.01f;
					ekfMeasurement.R[IDX(0,1,3)] = 0.0f;
					ekfMeasurement.R[IDX(1,0,3)] = 0.0f;
					ekfMeasurement.R[IDX(0,2,3)] = 0.0f;
					ekfMeasurement.R[IDX(2,0,3)] = 0.0f;
					ekfMeasurement.R[IDX(1,1,3)] = 0.01f;
					ekfMeasurement.R[IDX(1,2,3)] = 0.0f;
					ekfMeasurement.R[IDX(2,1,3)] = 0.0f;
					ekfMeasurement.R[IDX(2,2,3)] = 0.0f;
					ekfMeasurement.dim = 2;
					ekfMeasurement.measurementType = EKF_SR_MEAS_GPS_P_2D;

  					ekfStatus = EKF_innovateSR(&ekfMeasurement);
//
//					// vel update 2D case
//					ekfMeasurement.y[0] = gps_meas.velNED[0];// * magReciprocal;
//					ekfMeasurement.y[1] = gps_meas.velNED[1];// * magReciprocal;
//					ekfMeasurement.y[2] = 0.0f;// * magReciprocal;
//					ekfMeasurement.R[IDX(0,0,3)] = gps_meas.cov[6];
//					ekfMeasurement.R[IDX(0,1,3)] = gps_meas.cov[7];
//					ekfMeasurement.R[IDX(1,0,3)] = gps_meas.cov[7];
//					ekfMeasurement.R[IDX(0,2,3)] = 0.0f;
//					ekfMeasurement.R[IDX(2,0,3)] = 0.0f;
//					ekfMeasurement.R[IDX(1,1,3)] = gps_meas.cov[9];
//					ekfMeasurement.R[IDX(1,2,3)] = 0.0f;
//					ekfMeasurement.R[IDX(2,1,3)] = 0.0f;
//					ekfMeasurement.R[IDX(2,2,3)] = 0.0f;
//					ekfMeasurement.dim = 2;
//					ekfMeasurement.measurementType = EKF_SR_MEAS_GPS_V_2D;
//
//					ekfStatus = EKF_innovateSR(&ekfMeasurement);
				}
			}

//			if(xQueueReceive(mag_queue, &mag_meas, 0) == pdTRUE)
//			{
//				// normalize mag measurement
////				magReciprocal = 1.0f / sqrtf(mag_meas.mag[0]*mag_meas.mag[0]
////									       + mag_meas.mag[1]*mag_meas.mag[1]
////										   + mag_meas.mag[2]*mag_meas.mag[2]);
//
//				ekfMeasurement.y[0] = mag_meas.mag[0];// * magReciprocal;
//				ekfMeasurement.y[1] = mag_meas.mag[1];// * magReciprocal;
//				ekfMeasurement.y[2] = mag_meas.mag[2];// * magReciprocal;
//				ekfMeasurement.dim = 3;
//				ekfMeasurement.measurementType = EKF_SR_MEAS_MAG;
//
//				ekfStatus = EKF_innovateSR(&ekfMeasurement);
//
//				if(ekfStatus != EKF_OK)
//				{
//					// graceful exit
//					ekfFucked = true;
//				}
//			}
		}

		EKF_get_state_vector(ekf_debug.x_hat);
		ekf_debug.timestamp_ms = HAL_GetTick();
		uint32_t time1 = HAL_GetTick() - time0;

		xQueueOverwrite(ekf_queue, &ekf_debug);
		EKFStackData = (uint32_t)uxTaskGetStackHighWaterMark(NULL);
		ekf_debug.stack = EKFStackData;

		xSemaphoreGive(telem_semaphore);



	}
}




void task_mah(void *args)
{
	imu_measurement_t imu_meas;
	mag_measurement_t mag_meas = {0};
	gps_measurement_t gps_meas = {0};
	bool magAvailable = false;
	bool gpsAvailable = false;

	//mah_debug_t mah_debug = {0};
	nav_debug_t nav_debug = {0};

	float quat[4];

	while(1)
	{
		xSemaphoreTake(mah_semaphore, portMAX_DELAY);

		if(xQueueReceive(imu_queue, &imu_meas, 0) == pdTRUE)
		{
			mah_get_quat(quat);

			if(xQueueReceive(mag_queue, &mag_meas, 0) == pdTRUE)
			{
				magAvailable = true;
			}

			mah_propagate(imu_meas.IMUMeasurements, mag_meas.mag, magAvailable);
			magAvailable = false;

//			mah_get_quat(mah_debug.q);
//			mah_debug.timestamp_ms = HAL_GetTick();
//
//			xQueueOverwrite(mah_queue, &mah_debug);
//			xSemaphoreGive(telem_semaphore);

			if(xQueueReceive(gps_queue, &gps_meas, 0) == pdTRUE)
			{
				gpsAvailable = true;
			}


			nav_filt(imu_meas.IMUMeasurements,
					 gps_meas.posNED,
					 gps_meas.velNED,
					 quat,
					 gpsAvailable);
			gpsAvailable = false;


			nav_debug.timestamp_ms = HAL_GetTick();
			nav_filt_get_pos_vel(nav_debug.pos, nav_debug.vel);

			//mah_debug.stack = (uint32_t)uxTaskGetStackHighWaterMark(NULL);
			nav_debug.stack = (uint32_t)uxTaskGetStackHighWaterMark(NULL);

			xQueueOverwrite(nav_queue, &nav_debug);
			xSemaphoreGive(telem_semaphore);

		}




	}
}


// misc function code
static void form_initial_orientation(float *q)
{
	float IMUData[6];
	float magVector[3];

	ICM_read_accel_gyro(IMUData);
	HAL_Delay(10);
	LIS3MDL_read(magVector);


	float reciprocal = 1.0f / sqrtf(IMUData[0]*IMUData[0] + IMUData[1]*IMUData[1] + IMUData[2]*IMUData[2]);
	float t1b[3] = { -IMUData[0] * reciprocal,
					 -IMUData[1] * reciprocal,
					 -IMUData[2] * reciprocal };


	reciprocal = 1.0f / sqrtf(magVector[0]*magVector[0] + magVector[1]*magVector[1] + magVector[2]*magVector[2]);
	float magNorthVec[3] = { magVector[0] * reciprocal,
						     magVector[1] * reciprocal,
							 magVector[2] * reciprocal };

	float t2b[3];
	cross_prod(t1b, magNorthVec, t2b);
	reciprocal = 1.0f / sqrtf(t2b[0]*t2b[0] + t2b[1]*t2b[1] + t2b[2]*t2b[2]);
	t2b[0] *= reciprocal;
	t2b[1] *= reciprocal;
	t2b[2] *= reciprocal;

	float t3b[3];
	cross_prod(t1b, t2b, t3b);

	float TbTranspose[9] = {t1b[0], t1b[1], t1b[2],
						    t2b[0], t2b[1], t2b[2],
						    t3b[0], t3b[1], t3b[2]};



	float t1n[3] = {0.0f, 0.0f, 1.0f};
	float magNorthVecN[3] = {MAG_X, MAG_Y, MAG_Z};
	float t2n[3];
	cross_prod(t1n, magNorthVecN, t2n);
	reciprocal = 1.0f / sqrtf(t2n[0]*t2n[0] + t2n[1]*t2n[1] + t2n[2]*t2n[2]);
		t2n[0] *= reciprocal;
		t2n[1] *= reciprocal;
		t2n[2] *= reciprocal;

	float t3n[3];
	cross_prod(t1n, t2n, t3n);
	float Tn[9] = {t1n[0], t2n[0], t3n[0],
				   t1n[1], t2n[1], t3n[1],
			       t1n[2], t2n[2], t3n[2]};

	float rotMatBodyToNED[9];
	mat_mul(Tn, TbTranspose, rotMatBodyToNED, 3, 3, 3, 3);

	float basisx[3] = {rotMatBodyToNED[IDX(0,0,3)], rotMatBodyToNED[IDX(1,0,3)], rotMatBodyToNED[IDX(2,0,3)]};
	float basisy[3] = {rotMatBodyToNED[IDX(0,1,3)], rotMatBodyToNED[IDX(1,1,3)], rotMatBodyToNED[IDX(2,1,3)]};
	float basisz[3] = {rotMatBodyToNED[IDX(0,2,3)], rotMatBodyToNED[IDX(1,2,3)], rotMatBodyToNED[IDX(2,2,3)]};

	form_quat_from_basis(basisx, basisy, basisz, q);

}



static void apply_state_vector_configuration(float *posNED,
											 float *velNED,
											 float *q,
											 float barometerBiasVal)
{
	float x0Set[EKF_NUM_NOM_STATES] = {
			    0.0f, 0.0f, 0.0f,
				0.0f, 0.0f, 0.0f,
				q[0], q[1], q[2], q[3],
				BA_X0, BA_Y0, BA_Z0,
				BG_X0, BG_Y0, BG_Z0,
				BM_X0, BM_Y0, BM_Z0,
				barometerBiasVal
	    };
	    EKF_set_state_vector(x0Set);
}

static void apply_root_cov_configuration(float *R_GPS)
{
	float S0Set[EKF_NUM_ERR_STATES * EKF_NUM_ERR_STATES] = {0};
	S0Set[IDX(0, 0, EKF_NUM_ERR_STATES)] = 1.0f;
	S0Set[IDX(1, 1, EKF_NUM_ERR_STATES)] = 1.0f;
	S0Set[IDX(2, 2, EKF_NUM_ERR_STATES)] = 1.0f;

	S0Set[IDX(3, 3, EKF_NUM_ERR_STATES)] = 0.1f;
	S0Set[IDX(4, 4, EKF_NUM_ERR_STATES)] = 0.1f;
	S0Set[IDX(5, 5, EKF_NUM_ERR_STATES)] = 0.1f;

	S0Set[IDX(6, 6, EKF_NUM_ERR_STATES)] = S0_Q;
	S0Set[IDX(7, 7, EKF_NUM_ERR_STATES)] = S0_Q;
	S0Set[IDX(8, 8, EKF_NUM_ERR_STATES)] = S0_Q;

	S0Set[IDX(9, 9, EKF_NUM_ERR_STATES)] = S0_BA;
	S0Set[IDX(10, 10, EKF_NUM_ERR_STATES)] = S0_BA;
	S0Set[IDX(11, 11, EKF_NUM_ERR_STATES)] = S0_BA;

	S0Set[IDX(12, 12, EKF_NUM_ERR_STATES)] = S0_BG;
	S0Set[IDX(13, 13, EKF_NUM_ERR_STATES)] = S0_BG;
	S0Set[IDX(14, 14, EKF_NUM_ERR_STATES)] = S0_BG;

	S0Set[IDX(15, 15, EKF_NUM_ERR_STATES)] = S0_BM;
	S0Set[IDX(16, 16, EKF_NUM_ERR_STATES)] = S0_BM;
	S0Set[IDX(17, 17, EKF_NUM_ERR_STATES)] = S0_BM;

	S0Set[IDX(18, 18, EKF_NUM_ERR_STATES)] = S0_BB;

	EKF_set_root_cov_matrix(S0Set);
}

static void form_quat_from_basis(float r[3],
								 float u[3],
								 float f[3],
								 float q[4])
{
    float trace = r[0] + u[1] + f[2];

    if (trace > 0.0f) {
        float s = 0.5f / sqrtf(trace + 1.0f);
        q[0] = 0.25f / s;
        q[1] = (u[2] - f[1]) * s;
        q[2] = (f[0] - r[2]) * s;
        q[3] = (r[1] - u[0]) * s;
    } else if (r[0] > u[1] && r[0] > f[2]) {
        float s = 2.0f * sqrtf(1.0f + r[0] - u[1] - f[2]);
        q[0] = (u[2] - f[1]) / s;
        q[1] = 0.25f * s;
        q[2] = (u[0] + r[1]) / s;
        q[3] = (f[0] + r[2]) / s;
    } else if (u[1] > f[2]) {
        float s = 2.0f * sqrtf(1.0f + u[1] - r[0] - f[2]);
        q[0] = (f[0] - r[2]) / s;
        q[1] = (u[0] + r[1]) / s;
        q[2] = 0.25f * s;
        q[3] = (u[2] + f[1]) / s;
    } else {
        float s = 2.0f * sqrtf(1.0f + f[2] - r[0] - u[1]);
        q[0] = (r[1] - u[0]) / s;
        q[1] = (f[0] + r[2]) / s;
        q[2] = (u[2] + f[1]) / s;
        q[3] = 0.25f * s;
    }
}
