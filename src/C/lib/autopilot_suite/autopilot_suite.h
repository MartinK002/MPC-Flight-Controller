#ifndef AP_SUITE_H
#define AP_SUITE_H


// ***INCLUSIONS***
#include "matops.h"
#include "error_handling_suite.h"
#include <stdbool.h>
// ***END INCLUSIONS***

// ***DEFINITIONS AND MACROS***
#define AP_SWC_ID 1

#define DEG_TO_RAD_CONVERSION_CONST 0.017453f
#define ACCEL_DUE_GRAV 9.81f

#define AP_RUNTIME_FREQUENCY 20.0f
#define AP_DISCRETIZATION_TIME_CC (1.0f / AP_RUNTIME_FREQUENCY)

// Macro for converting degrees to radians
#define DEG2RAD(angle) ((angle * DEG_TO_RAD_CONVERSION_CONST))


// CASCADE CONTROLLER PARAMS
// Thrust controller
#define KP_T 0.5f
#define KI_T 0.1f
#define THROTTLE_START_PRESET 0.5f

// Altitude controller
#define KP_Z 0.2f
#define KI_Z 0.1f

// Euler to body rate conversion gains
#define KP_THETA_RATE 9.0f
#define KP_PHI_RATE 8.0f

// Angular rate controller gains
#define KP_ROLL_RATE 0.2f
#define KI_ROLL_RATE 0.2f
#define KP_PITCH_RATE 0.3f
#define KI_PITCH_RATE 0.8f
#define KP_YAW_RATE 0.5f
#define KI_YAW_RATE 0.2f

// Saturation definitions
#define VEL_MIN_CLAMP 0.5f

#define THETA_MAX DEG2RAD(45.0f)

#define PHI_DOT_MAX DEG2RAD(85.0f)

#define ROLL_RATE_MAX DEG2RAD(85.0f)
#define PITCH_RATE_DEFLECTION_MAX DEG2RAD(85.0f)
#define YAW_RATE_MAX DEG2RAD(85.0f)

#define AILERON_DEFLECTION_MAX DEG2RAD(30.0f)
#define ELEVATOR_DEFLECTION_MAX DEG2RAD(30.0f)
#define RUDDER_DEFLECTION_MAX DEG2RAD(30.0f)

#define THROTTLE_MAX 1.0f
#define THROTTLE_MIN 0.1f

// ***END DEFINITIONS AND MACROS***


// ***ENUMERATORS***

// Error feedback enumerator
typedef enum
{
    AP_ERR_OK = 0,                        // all good
    AP_ERR_NULL_PTR = -1,                 // null pointer 
    AP_ERR_VEL_NORM = 1,                  // failed at velocity norm calculaton
    AP_ERR_QUAT_TO_EUL_CONVERSION = 2,    // failed at quaternion to euler angle conversion
    AP_ERR_ANGULAR_RATE = 3,              // failed at angular rate transformation

} ap_suite_err_enum;

// ***END ENUMERATORS***



// ***FUNCTION DECLARATIONS***

static inline float clampf(float x, 
                           float lo, 
                           float hi);

// PI controller cascade SWC
ap_suite_err_enum cascade_controller(
                const float phiDes, 
                const float velDes, 
                const float zDes, 
                const float *stateVect,
                const float *gyroRates,
                float controlVect);


// L1 guidance SWC
ap_suite_err_enum L1_guidance(
                const float *posVect,
                const float *velVect,
                float *velDes,
                float *phiDes);

// ***END FUNCTION DECLARATIONS***

#endif