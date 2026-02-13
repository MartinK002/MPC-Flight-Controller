#include "HIL.h"

bool HIL_ParseEKF(const uint8_t *buf, 
                  uint16_t n, 
                  hil_ekf_pkt_t *pkt)
{
    if (n < sizeof(hil_ekf_pkt_t)) return false;

    if (buf[0] != SOF) return false;
    if (buf[1] != TYPE_EKF) return false;
    if (buf[3] != sizeof(pkt->payload)) return false;

    uint8_t crc = 0;
    for (int i = 0; i < n-1; i++) crc += buf[i];
    if (crc != buf[n-1]) return false;

    memcpy(pkt, buf, sizeof(hil_ekf_pkt_t));
    return true;
}


void HIL_SendControl(UART_HandleTypeDef *huart,
                     uint8_t seq,
                     float *u)
{
    hil_ctrl_pkt_t pkt;

    pkt.sof = SOF;
    pkt.type = TYPE_CTRL;
    pkt.seq = seq;
    pkt.len = sizeof(pkt.payload);  // 4 floats so 4 * 4 bytes = 16

    memcpy(pkt.payload, u, sizeof(pkt.payload));

    pkt.crc = 0;

    uint8_t *raw = (uint8_t *)&pkt;
    uint8_t crc = 0;

    for (int i = 0; i < sizeof(pkt)-1; i++)
        crc += raw[i];
    
    pkt.crc = crc;

    HAL_UART_Transmit(huart, raw, sizeof(pkt), 50);
}


