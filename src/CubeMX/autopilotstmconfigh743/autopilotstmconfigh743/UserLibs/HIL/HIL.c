#include "HIL.h"

bool HIL_ParseEKF(const uint8_t *buf, uint16_t n, hil_ekf_pkt_t *pkt)
{
    if (n < sizeof(hil_ekf_pkt_t)) return false;

    // 1. Find SOF
    int start = -1;
    for (uint16_t i = 0; i <= n - sizeof(hil_ekf_pkt_t); i++)
    {
        if (buf[i] == SOF)
        {
            start = i;
            break;
        }
    }

    if (start < 0) return false;

    const uint8_t *frame = &buf[start];

    // 2. Basic checks
    if (frame[1] != TYPE_EKF) return false;
    if (frame[3] != sizeof(pkt->payload)) return false;

    // 3. CRC
    uint8_t crc = 0;
    for (int i = 0; i < sizeof(hil_ekf_pkt_t) - 1; i++)
        crc += frame[i];

    if (crc != frame[sizeof(hil_ekf_pkt_t) - 1]) return false;

    // 4. Copy
    memcpy(pkt, frame, sizeof(hil_ekf_pkt_t));

    return true;
}


void HIL_SendControl(uint8_t seq, float *u)
{
    hil_ctrl_pkt_t pkt;

    pkt.sof  = SOF;
    pkt.type = TYPE_CTRL;
    pkt.seq  = seq;
    pkt.len  = sizeof(pkt.payload);

    memcpy(pkt.payload, u, sizeof(pkt.payload));

    uint8_t *raw = (uint8_t *)&pkt;

    uint8_t crc = 0;
    for (int i = 0; i < sizeof(pkt) - 1; i++)
        crc += raw[i];

    pkt.crc = crc;

    // Wait until USB is ready
    while (CDC_Transmit_FS(raw, sizeof(pkt)) == USBD_BUSY);
}



