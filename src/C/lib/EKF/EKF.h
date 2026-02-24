#ifndef EKF_H
#define EKF_H

// includes of dependencies
#include <stdbool.h>
#include "matops.h"

// definition of runtime frequency
#define EKF_RUNTIME_FREQ 100.0f
#define EKF_DISC_PERIOD (1.0f / EKF_RUNTIME_FREQ)

// definition of dimensions of various matrices and vectors
//
// NOTE: state vector layout is as follows
//      x = [pos(3x1) vel(3x1) quat(4x1) biasA(3x1) biasG(3x1) biasM(3x1) biasBaro(1x1)] -> 20x1
//  index     (0:2)     (3:5)    (6:9)    (10:12)    (13:15)    (16:18)      (19)
//
//      delta x = [pos(3x1) vel(3x1) errQuat(3x1) biasA(3x1) biasG(3x1) biasM(3x1) biasBaro(1x1)] -> 19x1
//  index           (0:2)     (3:5)     (6:8)       (9:11)    (12:14)     (15:17)      (18)
//

// index definitions of states in state vector
// position (0:2)
#define EKF_POS_X 0
#define EKF_POS_Y 1
#define EKF_POS_Z 2
// velocity (3:5)
#define EKF_VEL_X 3
#define EKF_VEL_Y 4
#define EKF_VEL_Z 5
// quaternion (6:9)
#define EKF_Q_0 6
#define EKF_Q_1 7
#define EKF_Q_2 8
#define EKF_Q_3 9
// accelerometer bias (10:12)
#define EKF_BA_X 10
#define EKF_BA_Y 11
#define EKF_BA_Z 12
// gyro bias (13:15)
#define EKF_BG_X 13
#define EKF_BG_Y 14
#define EKF_BG_Z 15
// mag bias (16:18)
#define EKF_BM_X 16
#define EKF_BM_Y 17
#define EKF_BM_Z 18
// barometer bias (19)
#define EKF_BB 19

// index of imu measurements
#define ACCEL_X 0
#define ACCEL_Y 1
#define ACCEL_Z 2
#define GYRO_X 3
#define GYRO_Y 4
#define GYRO_Z 5

#define EKF_NUM_ERR_STATES 19U
#define EKF_NUM_NOM_STATES 20U
#define EKF_NUM_NAV_STATES 9U
#define EKF_NUM_BIAS_STATES 10U

#define EKF_NUM_POSSIBLE_MEASUREMENTS 3U
#define EKF_GPS_MEAS_DIM 6U
#define EKF_MAG_MEAS_DIM 3U
#define EKF_BARO_MEAS_DIM 1U
#define EKF_MAX_MEAS_DIM EKF_GPS_MEAS_DIM

#define EKF_FN_NON_ZERO_ELEMENTS 16U
#define EKF_FB_NON_ZERO_ELEMENTS 22U

#define EKF_HMAG_NON_ZERO_ELEMENTS 9U

#define P_NUM_COLS EKF_NUM_ERR_STATES
#define P_NUM_ROWS EKF_NUM_ERR_STATES

#define PNN_NUM_ROWS EKF_NUM_NAV_STATES
#define PNN_NUM_COLS EKF_NUM_NAV_STATES

#define PNB_NUM_ROWS EKF_NUM_NAV_STATES
#define PNB_NUM_COLS EKF_NUM_BIAS_STATES

#define PBB_NUM_ROWS EKF_NUM_BIAS_STATES
#define PBB_NUM_COLS EKF_NUM_BIAS_STATES

// mag field unit vector parameters for Zagreb (normalized, NED frame)
#define SIN_I 0.8876f
#define COS_I 0.4604f
#define SIN_D 0.0857f
#define COS_D 0.9963f

#define MAG_X -(COS_I*COS_D)
#define MAG_Y -(COS_I*SIN_D)
#define MAG_Z -SIN_I

// barometer params
#define ACCEL_DUE_GRAV 9.81f
#define PRESS_ASL 101325.0f
#define TEMP_LAPSE 0.0065f
#define GAS_CONST 287.0057f
#define T0 288.15f
#define ALT_ASL 122.0f

#define Q_NUM_NON_ZERO_ELEMENTS 10U

const uint8_t QrowIdx[Q_NUM_NON_ZERO_ELEMENTS];
const uint8_t QcolIdx[Q_NUM_NON_ZERO_ELEMENTS];


const uint8_t Fn_col[EKF_FN_NON_ZERO_ELEMENTS];
const uint8_t rowPtrFn[9];
const uint8_t rowLenFn[9];

const uint8_t Fb_col[EKF_FB_NON_ZERO_ELEMENTS];
const uint8_t rowPtrFb[9];
const uint8_t rowLenFb[9];

// enum definitions
typedef enum
{
    EKF_OK = 1,
    EKF_OK_NO_MEAS_UPDATE = 2,
    EKF_ERR = -1,
    EKF_ERR_CHOL_FAILED = -2,
    EKF_ERR_DEFAULT_IN_INNOVATION = -3,
} EKF_status_enum;

typedef enum
{
    EKF_OK_NO_MEAS = -1,
    EKF_MEAS_GPS = 0,
    EKF_MEAS_MAG = 1,
    EKF_MEAS_BARO = 2,
    
} EKF_measurement_type;

// struct definitions
typedef struct
{
    float y[EKF_MAX_MEAS_DIM];              // value vector of measurement
    EKF_measurement_type measurementType;   // measurement type
    size_t dim;                             // dimension of y (how many elements aren't padding)
    bool measurementAvailable;

} EKF_measurement;


typedef struct  // for storing like terms in jacobian and state prop functions to save compute
{
    
    float r11, r12, r13;
    float r21, r22, r23;
    float r31, r32, r33;

} EKF_AttitudeCache;



// FUNCTIONS

// general EKF wrapper to be called in RTOS task
EKF_status_enum EKF_wrapper(const bool initialize,
                            const float *x_hat_init,
                            const float *P_init,
                            const float *IMUMeasurements,
                            float *x_hatNew,
                            float *PNew);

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
                             const EKF_measurement *measurements,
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
                                             const EKF_measurement *measurements,
                                             float *H);



#endif