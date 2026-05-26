#ifndef GPS_SUITE_H
#define GPS_SUITE_H

#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <stdlib.h>
#include "stm32h7xx_hal.h"
#include "EKF.h"
#include "FreeRTOS.h"
#include "queue.h"       // QueueHandle_t, xQueueCreate, xQueueSend etc
#include "semphr.h"      // SemaphoreHandle_t, xSemaphoreCreateMutex etc
#include "task.h"        // TaskHandle_t, vTaskDelay etc


#define GPS_DMA_BUF_SIZE 512U


// UBX format definitions
#define UBX_SYNC1 0xb5U
#define UBX_SYNC2 0x62U

// msg class byte values
#define UBX_NAV_PVT_CLASS 0x01
#define UBX_NAV_COV_CLASS 0x01

// msg ID
#define UBX_NAV_PVT_ID 0x07
#define UBX_NAV_COV_ID 0x36

// msg length values
#define UBX_NAV_PVT_LEN 92U
#define UBX_NAV_COV_LEN 64U

#define GPS_EARTH_RADIUS 6371000.0f

// position of NED origin
#define GPS_DEG_TO_RAD ((float)M_PI / 180.0f)
#define GPS_DEG_CONVERSION_CONSTANT 1e-7f

#define GPS_LAT_ORIGIN (45.850436407818165f * GPS_DEG_TO_RAD)
#define GPS_LON_ORIGIN (16.041092010636582f * GPS_DEG_TO_RAD)


#define GPS_PVT_NO_FIX 0U
#define GPS_PVT_DR_FIX 1U
#define GPS_PVT_2D_FIX 2U
#define GPS_PVT_3D_FIX 3U
#define GPS_PVT_GNSS_DR_FIX 4U
#define GPS_PVT_TO_FIX 5U

#define GPS_MAX_ITOW_DIFF 10 // max iTOW diff for pvt and cov to be considered in the same epoch


// parser state machine states
typedef enum
{
    UBX_WAIT_SYNC1,
    UBX_WAIT_SYNC2,
    UBX_WAIT_CLASS,
    UBX_WAIT_ID,
    UBX_WAIT_LENGTH1,
    UBX_WAIT_LENGTH2,
    UBX_WAIT_PAYLOAD,
    UBX_WAIT_CK_A,
    UBX_WAIT_CK_B

}ubx_state_t;


// parser structure
typedef struct
{
    ubx_state_t state;

    uint8_t msg_class;
    uint8_t msg_id;

    uint16_t length;
    uint16_t index;

    uint8_t ck_a;
    uint8_t ck_b;

    uint8_t payload[256];

    bool msg_ready;


} ubx_parser_t;


// nav pvt message data structure
typedef struct __attribute__((packed))
{
    uint32_t iTOW;
    uint16_t year;
    uint8_t month;
    uint8_t day;
    uint8_t hour;
    uint8_t min;
    uint8_t sec;
    uint8_t validityFlags;
    uint32_t tAcc;
    int32_t nano;
    uint8_t fixType;
    uint8_t fixStatusFlags;
    uint8_t additionalFlags;
    uint8_t numSV;
    int32_t lon;
    int32_t lat;
    int32_t height;
    int32_t hMSL;
    uint32_t hAcc;
    uint32_t vAcc;
    int32_t velN;
    int32_t velE;
    int32_t velD;
    int32_t gSpeed;
    int32_t headMot;
    uint32_t sAcc;
    uint32_t headAcc;
    uint16_t pDOP;
    uint8_t additionalFlags1;
    uint8_t reservedNotApplicable[5];
    int32_t headVeh;
    int16_t magDec;
    uint16_t magAcc;

} ubx_nav_pvt_t;


// nav cov message data structure
typedef struct __attribute__((packed))
{
    uint32_t iTOW;
    uint8_t version;
    uint8_t posCovValid;
    uint8_t velCovValid;
    uint8_t reservedNotApplicable[9];

    float posCovNN;
    float posCovNE;
    float posCovND;
    float posCovEE;
    float posCovED;
    float posCovDD;

    float velCovNN;
    float velCovNE;
    float velCovND;
    float velCovEE;
    float velCovED;
    float velCovDD;

} ubx_nav_cov_t;


// staging struct
typedef struct
{
    ubx_nav_pvt_t nav;
    ubx_nav_cov_t cov;

    bool nav_valid;
    bool cov_valid;

} gps_staging_t;


// gps epoch struct
typedef struct
{
    ubx_nav_pvt_t nav;
    ubx_nav_cov_t cov;
} gps_epoch_t;


// covariance message status
typedef enum
{
    GPS_COV_OK,
    GPS_VEL_COV_BAD,
    GPS_POS_COV_BAD,
    GPS_COV_BAD,
    GPS_COV_DEGRADED,
} gps_cov_status;


// pvt message status
typedef enum
{
    GPS_PVT_3D_SOL,
    GPS_PVT_2D_SOL,
    GPS_PVT_BAD_SOL_NO_FIX,     // this includes dead-reckoning based fixes
} gps_pvt_status;


// DMA config and byte parsing
void gps_uart_dma_config(void);
void ubx_parse_byte(ubx_parser_t *p, uint8_t byte);


// get nav data and cov matrix
gps_cov_status gps_get_cov_matrix_from_nav_cov(ubx_nav_cov_t *cov, float *R_GPS);
gps_cov_status gps_get_cov_matrix_from_nav_pvt(ubx_nav_pvt_t *nav, ubx_nav_cov_t *cov, float *R_GPS);
gps_pvt_status gps_get_nav_data(ubx_nav_pvt_t *nav, float *posNED, float *velNED);


// processing pairing and getting current epoch
void gps_process_pairing(void);
bool gps_get_epoch(gps_epoch_t *out);
void gps_get_debug(uint32_t *bytes_rx, uint8_t *dma_stat, 
                   uint8_t *pstate, uint8_t *nav_v, 
                   uint8_t *cov_v, uint8_t *ep_ready);

void set_gps_origin_height(const float hMSL);

#endif
