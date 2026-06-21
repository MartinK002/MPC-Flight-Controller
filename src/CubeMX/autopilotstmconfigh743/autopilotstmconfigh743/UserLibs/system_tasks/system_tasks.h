#ifndef SYS_TSKS_H
#define SYS_TSKS_H

#include <stdint.h>
#include <string.h>
#include <stdbool.h>

#include "EKF.h"
#include "ICM_suite.h"
#include "BMP390_suite.h"
#include "LIS3MDL_suite.h"
#include "matops.h"
#include "gps_suite.h"
#include "cmsis_os.h"
#include "usbd_cdc_if.h"
#include "mahoney.h"
#include "nav_filt.h"

#include "FreeRTOS.h"
#include "queue.h"       // QueueHandle_t, xQueueCreate, xQueueSend etc
#include "semphr.h"      // SemaphoreHandle_t, xSemaphoreCreateMutex etc
#include "task.h"        // TaskHandle_t, vTaskDelay etc
//#include "timers.h"      // TimerHandle_t if you need software timers

// task period definitions in ms
#define IMU_TASK_PERIOD EKF_DISC_PERIOD*1000
#define BMP_TASK_PERIOD 20
#define GPS_TASK_PERIOD 200
#define MAG_TASK_PERIOD 12

#define DIAG_SOF 0x7E

// debug msg select
#define IMU_MSG 0U
#define BMP_MSG 0U
#define MAG_MSG 0U
#define GPS_MSG 0U

// sensor enable
#define IMU_EN 1U
#define BMP_EN 1U
#define MAG_EN 1U
#define GPS_EN 1U

typedef struct __attribute__((packed))
{
    uint8_t sof;
    uint8_t id;
    uint8_t len;
    uint8_t payload[128];
    uint8_t crc;
} diag_msg_t;

typedef enum
{
    ICMDiag,
    BMPDiag,
    GPSDiag,
    magDiag,
    ICMData,
    BMPData,
    GPSData,
    magData,
    ICMStack,
    BMPStack,
    GPSStack,
    magStack,
    GPSDebug,
	EKFDebug,
	mahDebug,
	navDebug,
} diag_msg_id;


// measurement type definitions
typedef struct __attribute__((packed)){
    uint32_t timestamp_ms;
    float IMUMeasurements[6];
    uint32_t stack;
} imu_measurement_t;

typedef struct __attribute__((packed)){
    uint32_t timestamp_ms;
    float pressure;
    uint32_t stack;
} baro_measurement_t;

typedef struct __attribute__((packed)){
    uint32_t timestamp_ms;
    float posNED[3];
    float velNED[3];
    float cov[12];
    uint8_t fix_type;
    uint32_t stack;
} gps_measurement_t;

typedef struct __attribute__((packed)){
    uint32_t timestamp_ms;
    float mag[3];
    uint32_t stack;
} mag_measurement_t;

typedef struct __attribute__((packed)){
    uint32_t bytes_received;
    uint8_t  dma_status;
    uint8_t  parser_state;
    uint8_t  nav_valid;
    uint8_t  cov_valid;
    uint8_t  epoch_ready_flag;
} gps_debug_t;

typedef struct __attribute__((packed)){
	uint32_t timestamp_ms;
	float x_hat[EKF_NUM_NOM_STATES];
	uint32_t stack;
} ekf_debug_t;

typedef struct __attribute__((packed)){
	uint32_t timestamp_ms;
	float q[4];
	uint32_t stack;
} mah_debug_t;

typedef struct __attribute__((packed)){
	uint32_t timestamp_ms;
	float pos[3];
	float vel[3];
	uint32_t stack;
} nav_debug_t;


extern QueueHandle_t imu_queue;
extern QueueHandle_t baro_queue;
extern QueueHandle_t gps_queue;
extern QueueHandle_t mag_queue;
extern QueueHandle_t ekf_queue;

extern SemaphoreHandle_t telem_semaphore;
extern SemaphoreHandle_t ekf_semaphore;
extern SemaphoreHandle_t errorHandler_semaphore;

extern SemaphoreHandle_t spi_mutex;
extern SemaphoreHandle_t i2c1_mutex;
extern SemaphoreHandle_t i2c2_mutex;
extern SemaphoreHandle_t cdc_mutex;

// system init
void system_init(void);

// task functions
void task_init(void *args);
void task_imu(void *args);
void task_baro(void *args);
void task_gps(void *args);
void task_mag(void *args);
void task_telemetry(void *args);
void task_ekf(void *args);
void task_mah(void *args);



#endif
