#include "gps_suite.h"

extern UART_HandleTypeDef huart2;


// parser
uint8_t gps_dma_buf[GPS_DMA_BUF_SIZE];
volatile uint16_t gps_old_pos = 0;
ubx_parser_t parser;

// sets up idle interrupt and disables halfway interrupt
// to be called after MX_USARTx_UART_Init();
void gps_uart_dma_config(void)
{
    HAL_UARTEx_ReceiveToIdle_DMA(&huart2, gps_dma_buf, GPS_DMA_BUF_SIZE);
    __HAL_DMA_DISABLE_IT(huart2.hdmarx, DMA_IT_HT);

    return;
}


void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart == &huart2)
    {
        uint16_t pos = GPS_DMA_BUF_SIZE - __HAL_DMA_GET_COUNTER(huart2.hdmarx);

        if (pos != gps_old_pos)
        {
            if (pos > gps_old_pos)
            {
                // Normal case
                for (uint16_t i = gps_old_pos; i < pos; i++)
                {
                    ubx_parse_byte(&parser, gps_dma_buf[i]);
                }
            }
            else
            {
                // Buffer wrapped
                for (uint16_t i = gps_old_pos; i < GPS_DMA_BUF_SIZE; i++)
                {
                    ubx_parse_byte(&parser, gps_dma_buf[i]);
                }

                for (uint16_t i = 0; i < pos; i++)
                {
                    ubx_parse_byte(&parser, gps_dma_buf[i]);
                }
            }

            gps_old_pos = pos;
        }
    }
}

void ubx_parse_byte(ubx_parser_t *p, uint8_t byte)
{
    switch(p->state)
    {
        case UBX_WAIT_SYNC1:
        {
            if(byte == UBX_SYNC1)
            {
                p->msg_ready = false;
                p->state = UBX_WAIT_SYNC2;
            }
            break;
        }

        case UBX_WAIT_SYNC2:
        {
            if(byte == UBX_SYNC2)
                p->state = UBX_WAIT_CLASS;
            else 
                p->state = UBX_WAIT_SYNC1;
            break;
        }

        case UBX_WAIT_CLASS:
        {
            p->msg_class = byte;
            p->ck_a = 0;
            p->ck_b = 0;
            p->ck_a += byte;
            p->ck_b += p->ck_a;
            p->state = UBX_WAIT_ID;
            break;
        }

        case UBX_WAIT_ID:
        {
            p->msg_id = byte;
            p->ck_a += byte;
            p->ck_b += p->ck_a;
            p->state = UBX_WAIT_LENGTH1;
            break;
        }

        case UBX_WAIT_LENGTH1:
        {
            p->length = byte;
            p->ck_a += byte;
            p->ck_b += p->ck_a;
            p->state = UBX_WAIT_LENGTH2;
            break;
        }

        case UBX_WAIT_LENGTH2:
        {
            p->length |= ((uint16_t)byte << 8);
            p->ck_a += byte;
            p->ck_b += p->ck_a;
            
            if(p->length > sizeof(p->payload))
            {
                p->state = UBX_WAIT_SYNC1;
                p->index = 0;
            }
            else
            {
                p->index = 0;
                p->state = UBX_WAIT_PAYLOAD;
            }
            break;
        }

        case UBX_WAIT_PAYLOAD:
        {
            p->payload[p->index++] = byte;
            p->ck_a += byte;
            p->ck_b += p->ck_a;

            if(p->index >= p->length)
                p->state = UBX_WAIT_CK_A;
            break;
        }

        case UBX_WAIT_CK_A:
        {
            if(byte == p->ck_a)
                p->state = UBX_WAIT_CK_B;
            else
                p->state = UBX_WAIT_SYNC1;
            break;
        }

        case UBX_WAIT_CK_B:
            if(byte == p->ck_b)
            {
                p->msg_ready = true;
            }
            p->state = UBX_WAIT_SYNC1;
            break;

    }
}