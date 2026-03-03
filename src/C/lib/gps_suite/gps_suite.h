#ifndef GPS_SUITE_H
#define GPS_SUITE_H

#include <stdint.h>
#include <stdbool.h>
#include "main.h"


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

typedef struct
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

    uint8_t reservedNotApplicable;

    int32_t headVeh;

    int16_t magDec;
    uint16_t magAcc;

} ubx_nav_pvt_t;

typedef struct
{
    uint32_t iTOW;
    uint8_t version;
    uint8_t posCovValid;
    uint8_t velCovValid;
    uint8_t reservedNotApplicable;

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

void gps_uart_dma_config(void);
void ubx_parse_byte(ubx_parser_t *p, uint8_t byte);

#endif