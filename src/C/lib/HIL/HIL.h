#ifndef HIL_H
#define HIL_H

#include <stdint.h>
#include <stdbool.h>
#include "usb_device.h"


#define SOF 0xAA
#define TYPE_EKF  0x01
#define TYPE_CTRL 0x02

typedef struct __attribute__((packed)) {
    uint8_t sof;
    uint8_t type;
    uint8_t seq;
    uint8_t len;
    float   payload[21];   // x_hat 0:17, gyroRates 18:20
    uint8_t crc;
} hil_ekf_pkt_t;

typedef struct __attribute__((packed)) {
    uint8_t sof;
    uint8_t type;
    uint8_t seq;
    uint8_t len;
    float   payload[4];    // u
    uint8_t crc;
} hil_ctrl_pkt_t;

bool HIL_ParseEKF(const uint8_t *buf, 
                  uint16_t n, 
                  hil_ekf_pkt_t *pkt);

void HIL_SendControl(UART_HandleTypeDef *huart,
                     uint8_t seq,
                     float *u);



#endif