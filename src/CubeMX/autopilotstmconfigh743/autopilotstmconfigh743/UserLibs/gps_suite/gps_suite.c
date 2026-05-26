#include "gps_suite.h"

extern UART_HandleTypeDef huart4;


// parser
__attribute__((aligned(32))) uint8_t gps_dma_buf[GPS_DMA_BUF_SIZE];
uint16_t gps_old_pos = 0;
ubx_parser_t parser = {0};

static gps_staging_t staging;
static gps_epoch_t paired_epoch;
static bool epoch_ready = false;

// sets up idle interrupt and disables halfway interrupt
// to be called after MX_USARTx_UART_Init();
void gps_uart_dma_config(void)
{
	// flush receive register and clear all error flags
	// must be done in this exact order
	volatile uint32_t tmp;
	tmp = huart4.Instance->ISR;   // read status register
	tmp = huart4.Instance->RDR;   // read data register to clear RXNE and overrun
	(void)tmp;

	// clear all error flags explicitly
	huart4.Instance->ICR = USART_ICR_ORECF   // overrun
						 | USART_ICR_NECF    // noise error
						 | USART_ICR_FECF    // framing error
						 | USART_ICR_PECF;   // parity error

	// reset HAL state
	huart4.ErrorCode = HAL_UART_ERROR_NONE;
	huart4.RxState   = HAL_UART_STATE_READY;

	HAL_StatusTypeDef dma_status = HAL_UARTEx_ReceiveToIdle_DMA(&huart4, gps_dma_buf, GPS_DMA_BUF_SIZE);
	(void)dma_status;
    __HAL_DMA_DISABLE_IT(huart4.hdmarx, DMA_IT_HT);
}

// uart rx interrupt definition
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart == &huart4)
    {
        SCB_InvalidateDCache_by_Addr((uint32_t*)gps_dma_buf, GPS_DMA_BUF_SIZE);

        uint16_t pos = GPS_DMA_BUF_SIZE - __HAL_DMA_GET_COUNTER(huart4.hdmarx);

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


// parse byte state machine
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
        {
            if(byte == p->ck_b)
            {
                p->msg_ready = true;
                if (p->msg_class == UBX_NAV_PVT_CLASS && 
                    p->msg_id == UBX_NAV_PVT_ID && 
                    p->length == sizeof(ubx_nav_pvt_t))
                {
                    memcpy(&staging.nav, p->payload, sizeof(staging.nav));
                    staging.nav_valid = true;
                }

                if (p->msg_class == UBX_NAV_COV_CLASS && 
                    p->msg_id == UBX_NAV_COV_ID && 
                    p->length == sizeof(ubx_nav_cov_t))
                {
                    memcpy(&staging.cov, p->payload, sizeof(staging.cov));
                    staging.cov_valid = true;
                }
            }
            p->state = UBX_WAIT_SYNC1;

            break;
        }

    }
}



gps_cov_status gps_get_cov_matrix_from_nav_cov(ubx_nav_cov_t *cov, float *R_GPS)
{

    // This function extracts the gps measurement covariance matrix from the NAV_COV message
    // This function assumes a 3D fix has been acquired and fills out the R_GPS row major array accordingly.
    // The output of this function must be pre-processed according to the PVT fix type before injecting into the EKF.


//    for(size_t i = 0; i < 12; i++)
//    {
//        R_GPS[i] = 0.0f;
//    }

    bool posValid = false;
    bool velValid = false;
    if(cov->posCovValid)
    {
        R_GPS[0] = cov->posCovNN;
        R_GPS[1] = cov->posCovNE;
        R_GPS[2] = cov->posCovND;
        R_GPS[3] = cov->posCovEE;
        R_GPS[4] = cov->posCovED;
        R_GPS[5] = cov->posCovDD;
        posValid = true;

    }

    if(cov->velCovValid)
    {
        R_GPS[6] = cov->velCovNN;
        R_GPS[7] = cov->velCovNE;
        R_GPS[8] = cov->velCovND;
        R_GPS[9] = cov->velCovEE;
        R_GPS[10] = cov->velCovED;
        R_GPS[11] = cov->velCovDD;
        velValid = true;
    }

    if(posValid && velValid)
        return GPS_COV_OK;

    else if(posValid && !velValid)
        return GPS_VEL_COV_BAD;

    else if(velValid && !posValid)
        return GPS_POS_COV_BAD;

    else
        return GPS_COV_BAD;


}

gps_cov_status gps_get_cov_matrix_from_nav_pvt(ubx_nav_pvt_t *nav, ubx_nav_cov_t *cov, float *R_GPS)
{

    // This function extracts the covariance matrix in case the covariance message is invalid.
    // This is done by using accuracy estimates in the PVT message to estimate measurement variance.
    // The output R_GPS is the row major upper triangle of the eponymous measurement covariance matrix.
    // This output array must be adapted and pre-processed before use in the EKF much like the position and velocity measurements,
    // i.e. depending on the fix type.

    
    switch(nav->fixType)
    {
        case(GPS_PVT_NO_FIX):
        {
            return GPS_COV_BAD;
        }

        case(GPS_PVT_3D_FIX):
        {
            float hAcc = (float)(nav->hAcc) / 1000;
            float vAcc = (float)(nav->vAcc) / 1000;

            if(cov->posCovValid == 0)
            {
                R_GPS[0] = hAcc * hAcc;
                R_GPS[1] = 0.0f;
                R_GPS[2] = 0.0f;
                R_GPS[3] = hAcc * hAcc;
                R_GPS[4] = 0.0f;
                R_GPS[5] = vAcc * vAcc;
            }

            float sAcc = (float)(nav->sAcc) / 1000;
            if(cov->velCovValid == 0)
            {
                R_GPS[6] = sAcc * sAcc;
                R_GPS[7] = 0.0f;
                R_GPS[8] = 0.0f;
                R_GPS[9] = sAcc * sAcc;
                R_GPS[10] = 0.0f;
                R_GPS[11] = sAcc * sAcc;
            }


            return GPS_COV_DEGRADED;
        }

        case(GPS_PVT_2D_FIX):
        {
            float hAcc = (float)(nav->hAcc) / 1000;

            if(cov->posCovValid == 0)
            {
                R_GPS[0] = hAcc * hAcc;
                R_GPS[1] = 0.0f;
                R_GPS[2] = 0.0f;
                R_GPS[3] = hAcc * hAcc;
                R_GPS[4] = 0.0f;
                R_GPS[5] = 0.0f;
            }

            float sAcc = (float)(nav->sAcc) / 1000;

            if(cov->velCovValid == 0)
            {
                R_GPS[6] = sAcc * sAcc;
                R_GPS[7] = 0.0f;
                R_GPS[8] = 0.0f;
                R_GPS[9] = sAcc * sAcc;
                R_GPS[10] = 0.0f;
                R_GPS[11] = 0.0f;
            }


            return GPS_COV_DEGRADED;
        }

        default:
        {
            return GPS_COV_BAD;
        }
    }
}

float GPS_HOME_ALT = ALT_ASL;

gps_pvt_status gps_get_nav_data(ubx_nav_pvt_t *nav, float *posNED, float *velNED)
{

    // This function extracts the navigation data from the UBX nav message and converts it to NED values
    // The function only populates the output vectors posNED and velNED if fix is valid and if
    // the fix is 2D or 3D.
    // In the latter respective cases, the pos and vel vectors are filled accordingly.
    // This function does not pre-process the EKF measurement data, it has to be done separately.

    // no sol if fix invalid (0) or if lat lon height is invalid (1)
    if(((nav->fixStatusFlags >> 0) & 1) == 0 ||
       ((nav->additionalFlags1 >> 0) & 1) == 1)
        return GPS_PVT_BAD_SOL_NO_FIX;
    
    switch(nav->fixType)
    {
        case(GPS_PVT_NO_FIX):
        {
            return GPS_PVT_BAD_SOL_NO_FIX;
        }

        case(GPS_PVT_3D_FIX):
        {
            // convert to radians and scale from 1e7
            float lat = (float)nav->lat * GPS_DEG_CONVERSION_CONSTANT * GPS_DEG_TO_RAD;
            float lon = (float)nav->lon * GPS_DEG_CONVERSION_CONSTANT * GPS_DEG_TO_RAD;

            // get position values wrt lat and longitude
            float posN = GPS_EARTH_RADIUS * (lat - GPS_LAT_ORIGIN);
            float posE = GPS_EARTH_RADIUS * cosf(GPS_LAT_ORIGIN) * (lon - GPS_LON_ORIGIN);
            float posD = - ((float)nav->hMSL / 1000 - GPS_HOME_ALT);

            // scale from mm/s to m/s
            float velN = (float)(nav->velN) / 1000;
            float velE = (float)(nav->velE) / 1000;
            float velD = (float)(nav->velD) / 1000;

            // export to position and velocity vector
            posNED[0] = posN;
            posNED[1] = posE;
            posNED[2] = posD;

            velNED[0] = velN;
            velNED[1] = velE;
            velNED[2] = velD;

            return GPS_PVT_3D_SOL;
        }

        case(GPS_PVT_2D_FIX):
        {
            // convert to radians and scale from 1e7
           float lat = (float)nav->lat * GPS_DEG_CONVERSION_CONSTANT * GPS_DEG_TO_RAD;
           float lon = (float)nav->lon * GPS_DEG_CONVERSION_CONSTANT * GPS_DEG_TO_RAD; 
           
           // get position values wrt lat and longitude
           float posN = GPS_EARTH_RADIUS * (lat - GPS_LAT_ORIGIN);
           float posE = GPS_EARTH_RADIUS * cosf(GPS_LAT_ORIGIN) * (lon - GPS_LON_ORIGIN);

           // scale from mm/s to m/s
           float velN = (float)(nav->velN) / 1000;
           float velE = (float)(nav->velE) / 1000;

           // export to measurement vector
           // in 2D case we set D components to 0
           posNED[0] = posN;
           posNED[1] = posE;
           posNED[2] = 0.0f;

           velNED[0] = velN;
           velNED[1] = velE;
           velNED[2] = 0.0f;

           return GPS_PVT_2D_SOL;
        }

        default:
        {
            // covers the cases where dead reckoning is involved
            return GPS_PVT_BAD_SOL_NO_FIX;
        }
    }
    
    
}



void gps_process_pairing(void)
{
    taskENTER_CRITICAL();

    if(staging.nav_valid && staging.cov_valid)
    {
        if(abs((int32_t)(staging.nav.iTOW - staging.cov.iTOW)) <= GPS_MAX_ITOW_DIFF)
        {
            

            paired_epoch.nav = staging.nav;
            paired_epoch.cov = staging.cov;

            epoch_ready = true;

            staging.nav_valid = false;
            staging.cov_valid = false;

        }
        else
        {
            // Handle mismatch:
            // Keep the newer one, discard the older one

            if(staging.nav.iTOW > staging.cov.iTOW)
            {
                staging.cov_valid = false;
                epoch_ready = false;
            }
            else
            {
                staging.nav_valid = false;
                epoch_ready = false;
            }
        }
    }
    taskEXIT_CRITICAL();
}

bool gps_get_epoch(gps_epoch_t *out)
{
    taskENTER_CRITICAL();
    if(!epoch_ready)
    {
        taskEXIT_CRITICAL();
        return false;
    }

    *out = paired_epoch;
    epoch_ready = false;

    taskEXIT_CRITICAL();

    return true;
}

void set_gps_origin_height(const float hMSL)
{
	GPS_HOME_ALT = hMSL;
}
