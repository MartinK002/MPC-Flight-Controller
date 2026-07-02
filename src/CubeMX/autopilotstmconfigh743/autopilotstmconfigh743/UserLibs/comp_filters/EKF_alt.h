#ifndef EKF_ALT_H
#define EKF_ALT_H

// includes of dependencies
#include <stdbool.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "matops.h"
#include "global_constants.h"

// definition of runtime frequency
#define EKF_RUNTIME_FREQ_NAV 100.0f
#define EKF_DISC_PERIOD_NAV (1.0f / EKF_RUNTIME_FREQ_NAV)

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
// accelerometer bias (10:12)
#define EKF_BA_X 6
#define EKF_BA_Y 7
#define EKF_BA_Z 8
// barometer bias (19)
#define EKF_BB 9

// index of imu measurements
#define ACCEL_X 0
#define ACCEL_Y 1
#define ACCEL_Z 2
#define GYRO_X 3
#define GYRO_Y 4
#define GYRO_Z 5

#define EKF_NUM_STATES 10U

#define EKF_NUM_POSSIBLE_MEASUREMENTS 3U
#define EKF_GPS_MEAS_DIM 3U
#define EKF_BARO_MEAS_DIM 1U
#define EKF_MAX_MEAS_DIM EKF_GPS_MEAS_DIM

#define EKF_FN_NON_ZERO_ELEMENTS 16U
#define EKF_FB_NON_ZERO_ELEMENTS 22U
#define EKF_FB_NUM_ROWS 6U
#define EKF_FB_ROW_OFFSET 3U

#define EKF_HMAG_NON_ZERO_ELEMENTS 9U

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
#define EKF_SR_GPS_MEAS_DIM 6U // this time, we split the gps measurement into position and velocity
#define EKF_SR_MAG_MEAS_DIM 3U
#define EKF_SR_BARO_MEAS_DIM 1U
#define EKF_SR_MAX_MEAS_DIM EKF_SR_GPS_MEAS_DIM
#define EKF_SR_GPS_MEAS_DIM_2D 2U

// initial values for bias estimates
#define BA_X0 -0.2826f
#define BA_Y0 0.3747f
#define BA_Z0 -0.3434f


// SR EKF
typedef enum
{
    EKF_SR_BARO,
	EKF_SR_GPS

} EKF_measurement_type_SR_nav;

// struct definitions
typedef struct
{
    float y[EKF_SR_MAX_MEAS_DIM];              // value vector of measurement
    EKF_measurement_type_SR_nav measurementType;   // measurement type
    size_t dim;                             // dimension of y (how many elements aren't padding)
    float R[EKF_SR_MAX_MEAS_DIM * EKF_SR_MAX_MEAS_DIM];	// root for all except GPS measurements

} EKF_measurement_SR_nav;

typedef enum
{
    EKF_NAV_OK,
    EKF_NAV_ERR_CHOL_FAILED,
} EKF_status_enum_nav;

EKF_status_enum_nav EKF_propagateSR_nav(const float *IMUMeasurements,
									    const float *quat);

EKF_status_enum_nav EKF_update_GPS_SR(const EKF_measurement_SR_nav *singleMeasurement);

EKF_status_enum_nav EKF_update_baro_SR(const EKF_measurement_SR_nav *singleMeasurement);

EKF_status_enum_nav EKF_update_baro_alt_SR(const EKF_measurement_SR_nav *singleMeasurement);

void EKF_set_state_vector(float *xSet);
void EKF_get_state_vector(float *xGet);
void EKF_set_cov_root(float *SSet);
void EKF_get_cov_root(float *SGet);

#endif
