#ifndef EKF_H
#define EKF_H

// includes of dependencies
#include <stdbool.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>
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
#define EKF_FB_NUM_ROWS 6U
#define EKF_FB_ROW_OFFSET 3U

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

#define MAG_X (COS_I*COS_D)
#define MAG_Y (COS_I*SIN_D)
#define MAG_Z SIN_I

// barometer params
#define ACCEL_DUE_GRAV 9.81f
#define PRESS_ASL 101325.0f
#define TEMP_LAPSE 0.0065f
#define GAS_CONST 287.0057f
#define T0 288.15f
#define ALT_ASL 167.9f

// SR EKF
#define Q_NUM_NON_ZERO_ELEMENTS 22U
#define Q12_NUM_NON_ZERO_ELEMENTS 31U

#define EKF_SR_NUM_POSSIBLE_MEASUREMENTS 3U
#define EKF_SR_GPS_MEAS_DIM 3U // this time, we split the gps measurement into position and velocity
#define EKF_SR_MAG_MEAS_DIM 3U
#define EKF_SR_BARO_MEAS_DIM 1U
#define EKF_SR_MAX_MEAS_DIM EKF_SR_GPS_MEAS_DIM
#define EKF_SR_GPS_MEAS_DIM_2D 2U

// initial values for bias estimates
#define BA_X0 0.0f
#define BA_Y0 0.0f
#define BA_Z0 0.0f
#define BG_X0 0.0f
#define BG_Y0 0.0f
#define BG_Z0 0.0f
#define BM_X0 0.0f
#define BM_Y0 0.0f
#define BM_Z0 0.0f
#define BB_0 0.0f

#define S0_Q sqrtf(0.1f)
#define S0_BA sqrtf(0.1f)
#define S0_BG sqrtf(0.1f)
#define S0_BM sqrtf(0.1f)
#define S0_BB sqrtf(0.1f)


// enum definitions
typedef enum
{
    EKF_OK,
    EKF_OK_NO_MEAS_UPDATE,
    EKF_ERR,
    EKF_ERR_CHOL_FAILED,
    EKF_ERR_DEFAULT_IN_INNOVATION,
} EKF_status_enum;


typedef struct  // for storing like terms in jacobian and state prop functions to save compute
{
    
    float r11, r12, r13;
    float r21, r22, r23;
    float r31, r32, r33;

} EKF_AttitudeCache;


// SR EKF
typedef enum
{
    EKF_SR_OK_NO_MEAS,
    EKF_SR_MEAS_GPS_P,
    EKF_SR_MEAS_GPS_V,
	EKF_SR_MEAS_GPS_P_2D,
	EKF_SR_MEAS_GPS_V_2D,
    EKF_SR_MEAS_MAG,
    EKF_SR_MEAS_BARO,
    
} EKF_measurement_type_SR;

// struct definitions
typedef struct
{
    float y[EKF_SR_MAX_MEAS_DIM];              // value vector of measurement
    EKF_measurement_type_SR measurementType;   // measurement type
    size_t dim;                             // dimension of y (how many elements aren't padding)
    bool measurementAvailable;
    float R[EKF_SR_MAX_MEAS_DIM * EKF_SR_MAX_MEAS_DIM];	// root for all except GPS measurements

} EKF_measurement_SR;



// FUNCTIONS
void EKF_set_state_vector(const float *x_set);
void EKF_set_root_cov_matrix(const float *S_set);
void EKF_get_state_vector(float *x_get);
void EKF_get_root_cov_matrix(float *S_get);
// SREKF STUFF
EKF_status_enum EKF_wrapper_SR(const bool initialize,
                               const float *x_hat_init,
                               const float *S_init,
                               const float *IMUMeasurements,
                               const EKF_measurement_SR *measurements,
                               const size_t numMeasurements,
                               float *x_hatNew,
                               float *SNew);

EKF_status_enum EKF_propagateSR(const float *x_hat0, 
                                const float *S0, 
                                const float *IMUMeasurements, 
                                float *x_hatNew, 
                                float *SNew);

EKF_status_enum EKF_innovateSR(const float *x_hat0, 
                               const float *S0,
                               const EKF_measurement_SR *singleMeasurement,
                               float *x_hatNew, 
                               float *SNew);
#endif
