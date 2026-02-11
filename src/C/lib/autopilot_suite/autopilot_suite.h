#ifndef AP_SUITE_H
#define AP_SUITE_H


// ***INCLUSIONS***
#include "matops.h"
#include "error_handling_suite.h"
#include <stdbool.h>
// ***END INCLUSIONS***

// ***DEFINITIONS AND MACROS***
#define AP_SWC_CC_ID 1
#define AP_SWC_L1_ID 2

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
#define PHI_MAX DEG2RAD(45.0f)

#define PHI_DOT_MAX DEG2RAD(85.0f)

#define ROLL_RATE_MAX DEG2RAD(85.0f)
#define PITCH_RATE_MAX DEG2RAD(85.0f)
#define YAW_RATE_MAX DEG2RAD(85.0f)

#define AILERON_DEFLECTION_MAX DEG2RAD(30.0f)
#define ELEVATOR_DEFLECTION_MAX DEG2RAD(30.0f)
#define RUDDER_DEFLECTION_MAX DEG2RAD(30.0f)

#define THROTTLE_MAX 1.0f
#define THROTTLE_MIN 0.1f

// L1 GUIDANCE PARAMS
#define DAMPING_FACTOR 0.707f
#define PERIOD_LINE 10.0f
#define PERIOD_ARC 5.0f

#define Q_L_LINE (PERIOD_LINE * DAMPING_FACTOR / MAT_OPS_PI)
#define Q_L_ARC (PERIOD_ARC * DAMPING_FACTOR / MAT_OPS_PI)
#define K_L (4.0f * DAMPING_FACTOR * DAMPING_FACTOR)

#define PREV_BEARING_DEINITIALIZE -1e9f

// init type for autopilot error enum
typedef uint32_t ap_err_t;

// ***END DEFINITIONS AND MACROS***


// ***ENUMERATORS***

// Error feedback enumerator
typedef enum
{
    AP_ERR_OK = 0,                        // all good
    AP_ERR_NULL_PTR = 255,                // null pointer 
    AP_ERR_VEL_NORM = 1,                  // failed at velocity norm calculaton
    AP_ERR_QUAT_TO_EUL_CONVERSION = 2,    // failed at quaternion to euler angle conversion
    AP_ERR_ANGULAR_RATE = 3,              // failed at angular rate transformation
    AP_ERR_GUIDANCE_END_REQUEST = 4,      // last segment flown, guidance to terminate
    AP_ERR_MATMUL = 5,                    // error with matrix multiplication
    AP_ERR_MATADDSUB = 6,                 // error with matrix addition/subtraction
    AP_ERR_NORM = 7,                      // error with norm computation
    AP_ERR_MATSCALE = 8,                  // error with matrix scaling
    AP_ERR_NORMVEC = 9,                   // error with vector normalization
    AP_ERR_DOTPRODUCT = 10,               // error with dot product
    AP_ERR_BAD_SEGMENT_LABEL = 11,        // bad segment label (not in l1_segment_mode enum)
} ap_suite_err_enum;

typedef enum
{
    L1_LINE = 0,
    L1_ARC_TRANSITION = 1,
    L1_LOITER = 2,
} l1_segment_mode;

// ***END ENUMERATORS***

// ***STRUCTS***

typedef struct
{
    float startPoint[2];
    float startAlt;
    float endPoint[2];
    float endAlt;
    float threshold;
    float centerPoint[2];
    int8_t loitDir;
    float desiredVel;
    float radius;
    float numTurns;
    size_t numSegments;

    l1_segment_mode mode;
}wp_segment;

// ***END STRUCTS***

// ***FUNCTION DECLARATIONS***

static inline float clampf(float x, 
                           float lo, 
                           float hi);

// PI controller cascade SWC
ap_err_t cascade_controller(
                const float phiDes, 
                const float velDes, 
                const float zDes, 
                const float *stateVect,
                const float *gyroRates,
                float *controlVect,
                const bool initialize);


// L1 guidance SWC
ap_err_t L1_guidance(
                const float *posVect,
                const float *velVect,
                const wp_segment *segments,
                const size_t numSegments,
                float *phiDes,
                float *velDes,
                float *zDes,
                const bool initialize);
// ***END FUNCTION DECLARATIONS***

#endif