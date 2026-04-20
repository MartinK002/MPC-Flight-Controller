#include "system_tasks.h"


QueueHandle_t imu_queue  = NULL;
QueueHandle_t baro_queue = NULL;
QueueHandle_t gps_queue  = NULL;
QueueHandle_t mag_queue  = NULL;

SemaphoreHandle_t telem_semaphore = NULL;

SemaphoreHandle_t spi_mutex  = NULL;
SemaphoreHandle_t i2c1_mutex = NULL;
SemaphoreHandle_t i2c2_mutex = NULL;
SemaphoreHandle_t cdc_mutex = NULL;

static bool rtosRunning = false;

volatile UBaseType_t imu_watermark = 0;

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


void system_init(void)
{
    HAL_Delay(3000);

    // test transmit to verify USB is alive
    uint8_t test = 0xAA;
    send_diag_msg(ICMDiag, &test, 1);
    HAL_Delay(500);

    // imu_queue  = xQueueCreate(1, sizeof(imu_measurement_t));
    // baro_queue = xQueueCreate(1, sizeof(baro_measurement_t));
    // gps_queue  = xQueueCreate(1, sizeof(gps_measurement_t));
    // mag_queue  = xQueueCreate(1, sizeof(mag_measurement_t));
    
    // telem_semaphore = xSemaphoreCreateBinary();

    // spi_mutex  = xSemaphoreCreateMutex();
    // i2c1_mutex = xSemaphoreCreateMutex();
    // i2c2_mutex = xSemaphoreCreateMutex();
    // cdc_mutex = xSemaphoreCreateMutex();

    HAL_Delay(3000);

    // verify SPI connection to ICM and apply config
    uint8_t payload;
    ICM_status_t ICMStatus = ICM_initialize(ICM_GYRO_SCALE_250, ICM_ACCEL_SCALE_4);
    payload = (uint8_t)ICMStatus;
    send_diag_msg(ICMDiag, &payload, sizeof(payload));

    // verify I2C connection to BMP and apply config
    BMP_status_t BMPStatus = BMP390_initialize();
    payload = (uint8_t)BMPStatus;
    send_diag_msg(BMPDiag, &payload, sizeof(payload));

    // wait for GPS fix to be acquired
    float posNED[3] = {0};
    float velNED[3] = {0};
    gps_uart_dma_config();  // apply dma config and start parser
    gps_epoch_t gpsEpoch;
    while(1)
    {
        // pair nav and cov messages into staging container
        gps_process_pairing();
        if(gps_get_epoch(&gpsEpoch)) // get current epoch from staging container if present and verify fix,
        {                            // repeat until fix acquired
            gps_pvt_status pvtStatus = gps_get_nav_data(&gpsEpoch.nav, posNED, velNED);
            if(pvtStatus != GPS_PVT_BAD_SOL_NO_FIX)
            {
                payload = (uint8_t)pvtStatus;
                send_diag_msg(GPSDiag, &payload, sizeof(payload));
                break;
            }
            else
                HAL_Delay(1000);
        }
        else
            HAL_Delay(100);
    }

    //     // task attributes
    // const osThreadAttr_t imu_attr = {
    //     .name       = "task_imu",
    //     .stack_size = 1024,
    //     .priority   = osPriorityHigh
    // };
    // const osThreadAttr_t baro_attr = {
    //     .name       = "task_baro",
    //     .stack_size = 1024,
    //     .priority   = osPriorityNormal
    // };
    // const osThreadAttr_t gps_attr = {
    //     .name       = "task_gps",
    //     .stack_size = 1024,
    //     .priority   = osPriorityNormal
    // };
    // const osThreadAttr_t telem_attr = {
    //     .name       = "task_telemetry",
    //     .stack_size = 1024,
    //     .priority   = osPriorityLow
    // };

    // // create tasks
    // osThreadNew(task_imu,       NULL, &imu_attr);
    // osThreadNew(task_baro,      NULL, &baro_attr);
    // osThreadNew(task_gps,       NULL, &gps_attr);
    // osThreadNew(task_telemetry, NULL, &telem_attr);

    rtosRunning = true;
    while(1)
    {
        
    }

}

void task_init(void *args)
{

    imu_queue  = xQueueCreate(1, sizeof(imu_measurement_t));
    baro_queue = xQueueCreate(1, sizeof(baro_measurement_t));
    gps_queue  = xQueueCreate(1, sizeof(gps_measurement_t));
    mag_queue  = xQueueCreate(1, sizeof(mag_measurement_t));
    
    telem_semaphore = xSemaphoreCreateBinary();

    spi_mutex  = xSemaphoreCreateMutex();
    i2c1_mutex = xSemaphoreCreateMutex();
    i2c2_mutex = xSemaphoreCreateMutex();
    cdc_mutex = xSemaphoreCreateMutex();

    // // test transmit to verify USB is alive
    // uint8_t test = 0xAA;
    // send_diag_msg(ICMDiag, &test, 1);
    // HAL_Delay(500);

    // verify SPI connection to ICM and apply config
    uint8_t payload;
    ICM_status_t ICMStatus = ICM_initialize(ICM_GYRO_SCALE_250, ICM_ACCEL_SCALE_4);
    payload = (uint8_t)ICMStatus;
    send_diag_msg(ICMDiag, &payload, sizeof(payload));

    // verify I2C connection to BMP and apply config
    BMP_status_t BMPStatus = BMP390_initialize();
    payload = (uint8_t)BMPStatus;
    send_diag_msg(BMPDiag, &payload, sizeof(payload));

    // verify I2C connection to mag and apply config
    mag_status_t magStatus = LIS3MDL_init(MAG_ODR_80, MAG_SCALE_4G);
    payload = (uint8_t)magStatus;
    send_diag_msg(magDiag, &payload, sizeof(payload));

    // wait for GPS fix to be acquired
    float posNED[3] = {0};
    float velNED[3] = {0};
    gps_uart_dma_config();  // apply dma config and start parser
    gps_epoch_t gpsEpoch;
    while(1)
    {
        // pair nav and cov messages into staging container
        gps_process_pairing();
        if(gps_get_epoch(&gpsEpoch)) // get current epoch from staging container if present and verify fix,
        {                            // repeat until fix acquired
            gps_pvt_status pvtStatus = gps_get_nav_data(&gpsEpoch.nav, posNED, velNED);
            if(pvtStatus != GPS_PVT_BAD_SOL_NO_FIX)
            {
                payload = (uint8_t)pvtStatus;
                send_diag_msg(GPSDiag, &payload, sizeof(payload));
                break;
            }
            else
                HAL_Delay(1000);
        }
        else
            HAL_Delay(100);
    }

        // task attributes
    const osThreadAttr_t imu_attr = {
        .name       = "task_imu",
        .stack_size = 1024,
        .priority   = osPriorityHigh
    };
    const osThreadAttr_t baro_attr = {
        .name       = "task_baro",
        .stack_size = 1024,
        .priority   = osPriorityNormal
    };
    const osThreadAttr_t gps_attr = {
        .name       = "task_gps",
        .stack_size = 1024,
        .priority   = osPriorityNormal
    };
    const osThreadAttr_t telem_attr = {
        .name       = "task_telemetry",
        .stack_size = 1024,
        .priority   = osPriorityLow
    };

    // create tasks
    osThreadNew(task_imu,       NULL, &imu_attr);
    osThreadNew(task_baro,      NULL, &baro_attr);
    osThreadNew(task_gps,       NULL, &gps_attr);
    osThreadNew(task_telemetry, NULL, &telem_attr);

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
        xSemaphoreGive(telem_semaphore);

        meas.stack = (uint32_t)uxTaskGetStackHighWaterMark(NULL);

        vTaskDelay(pdMS_TO_TICKS(IMU_TASK_PERIOD));
    }
}

void task_gps(void *args)
{
    gps_measurement_t meas;
    gps_epoch_t gpsEpoch;
    while(1)
    {
        gps_process_pairing();
        if(gps_get_epoch(&gpsEpoch))
        {
            gps_pvt_status pvtStatus = gps_get_nav_data(
                &gpsEpoch.nav,
                meas.posNED,
                meas.velNED
            );
            if(pvtStatus != GPS_PVT_BAD_SOL_NO_FIX)
            {
                gps_cov_status covStatus = gps_get_cov_matrix_from_nav_cov(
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
            }
        }

        meas.stack = (uint32_t)uxTaskGetStackHighWaterMark(NULL);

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

        meas.stack = (uint32_t)uxTaskGetStackHighWaterMark(NULL);

        vTaskDelay(pdMS_TO_TICKS(BMP_TASK_PERIOD));
    }
}

void task_telemetry(void *args)
{
    imu_measurement_t  imu_meas;
    baro_measurement_t baro_meas;
    gps_measurement_t  gps_meas;

    while(1)
    {
        xSemaphoreTake(telem_semaphore, portMAX_DELAY);

        // send whatever is available, non blocking receives
        if(xQueuePeek(imu_queue, &imu_meas, 0) == pdTRUE)
        {
            send_diag_msg(ICMData, (uint8_t*)&imu_meas, sizeof(imu_meas));
        }
        if(xQueuePeek(baro_queue, &baro_meas, 0) == pdTRUE)
        {
            send_diag_msg(BMPData, (uint8_t*)&baro_meas, sizeof(baro_meas));
        }
        if(xQueuePeek(gps_queue, &gps_meas, 0) == pdTRUE)
        {
            send_diag_msg(GPSData, (uint8_t*)&gps_meas, sizeof(gps_meas));
        }
    }
}