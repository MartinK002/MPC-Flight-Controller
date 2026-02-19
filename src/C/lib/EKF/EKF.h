#ifndef EKF_H
#define EKF_H

#include <stdbool.h>

#define EKF_RUNTIME_FREQ 100.0f
#define EKF_DISC_PERIOD (1.0f / EKF_RUNTIME_FREQ)

// number of states
// x = [pos vel quat biasA biasG biasM biasBaro]
// delta x = [pos vel errQuat biasA biasG biasM biasBaro]
#define EKF_NUM_ERR_STATES 19U
#define EKF_NUM_NOM_STATES 20U
#define EKF_NUM_NAV_STATES 9U
#define EKF_NUM_BIAS_STATES 10U

#define EKF_FN_NON_ZERO_ELEMENTS 16U
#define EKF_FB_NON_ZERO_ELEMENTS 22U

#define P_NUM_COLS EKF_NUM_ERR_STATES
#define P_NUM_ROWS EKF_NUM_ERR_STATES

#define PNN_NUM_ROWS EKF_NUM_NAV_STATES
#define PNN_NUM_COLS EKF_NUM_NAV_STATES

#define PNB_NUM_ROWS EKF_NUM_NAV_STATES
#define PNB_NUM_COLS EKF_NUM_BIAS_STATES

#define PBB_NUM_ROWS EKF_NUM_BIAS_STATES
#define PBB_NUM_COLS EKF_NUM_BIAS_STATES

#define Q_NUM_NON_ZERO_ELEMENTS 10U

//const float Q[EKF_NUM_ERR_STATES*EKF_NUM_ERR_STATES];
const uint8_t QrowIdx[Q_NUM_NON_ZERO_ELEMENTS];
const uint8_t QcolIdx[Q_NUM_NON_ZERO_ELEMENTS];


const uint8_t Fn_col[EKF_FN_NON_ZERO_ELEMENTS];
const uint8_t rowPtrFn[9];
const uint8_t rowLenFn[9];

const uint8_t Fb_col[EKF_FB_NON_ZERO_ELEMENTS];
const uint8_t rowPtrFb[9];
const uint8_t rowLenFb[9];

typedef enum
{
    EKF_OK = 1,
    EKF_ERR = -1,
} EKF_status_enum;

typedef enum
{
    EKF_MEAS_GPS = 0,
    EKF_MEAS_BARO = 1,
    EKF_MEAS_MAG = 2,
} EKF_meas_enum;

typedef struct 
{
    EKF_meas_enum measEnumerator;
} EKF_meas_indexes;

typedef struct
{
    
    float r11, r12, r13;
    float r21, r22, r23;
    float r31, r32, r33;

} EKF_AttitudeCache;



// FUNCTIONS

// general EKF wrapper to be called in RTOS task
EKF_status_enum EKF_wrapper(const bool initilize,
                            float *x_hat,
                            float *P);

// propagate ekf one step
EKF_status_enum EKF_propagate(const float *x_hat0, 
                              const float *P0, 
                              const float *IMUMeasurements, 
                              float *x_hatNew, 
                              float *PNew);

// correct states based on measurements
EKF_status_enum EKF_innovate(const float *x_hat0, 
                             const float *P0, 
                             const float *IMUMeasurements,
                             const float *sensorMeasurements,
                             const EKF_meas_indexes *measurementIndexes,
                             float *x_hatNew, 
                             float *PNew);

// get discrete dynamic model jacobian                             
inline void EKF_get_sys_jacobian(const float *x_hat0,
                                 const float *IMUMeasurements,
                                 const EKF_AttitudeCache *cache,
                                 float *Fn,
                                 float *Fb);

// get measurement model jacobian for arrived measurements                        
EKF_status_enum EKF_get_measurement_jacobian(const float *x_hat0,
                                             const float *IMUMeasurements,
                                             const EKF_meas_indexes *measurementIndexes,
                                             float *H);



#endif