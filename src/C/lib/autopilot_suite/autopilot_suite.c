#include "autopilot_suite.h"


static inline float clampf(float x, float lo, float hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

ap_suite_err_enum cascade_controller(
                const float phiDes, 
                const float velDes, 
                const float zDes, 
                const float *stateVect,
                const float *gyroRates,
                float *controlVect,
                const bool initialize)
{
    if (!stateVect || !gyroRates || !controlVect)
        return AP_MAKE_ERR(AP_SWC_ID, AP_ERR_NULL_PTR, ERR_LOW_STAGE_NOT_APPLICABLE);

    
    static float integralT, integralZ, integralP, integralQ, integralR;
    static float thetaStart, throttleStart;
    if (initialize)
    {
        integralT = 0;
        integralZ = 0;
        integralP = 0;
        integralQ = 0;
        integralR = 0;
    }


    // Unpack inputs
    float z = stateVect[2];
    
    float velVector[3] = {stateVect[3],stateVect[4], stateVect[5]};
    float vel;
    mat_op_err_enum velNormCallback = norm2(velVector, &vel, 3);
    if (velNormCallback != MATH_ERR_OK) 
        return AP_MAKE_ERR(AP_SWC_ID, AP_ERR_VEL_NORM, velNormCallback);

    float p = gyroRates[0];
    float q = gyroRates[1];
    float r = gyroRates[2];

    float phi;
    float theta;
    float psi;
    float quat[4] = {stateVect[13], stateVect[14], stateVect[15], stateVect[16]};
    mat_op_err_enum quat2EulCallback = quat_to_eul(quat, &phi, &theta, &psi);
    if(quat2EulCallback != MATH_ERR_OK)
        return AP_MAKE_ERR(AP_SWC_ID, AP_ERR_QUAT_TO_EUL_CONVERSION, quat2EulCallback);

    // Prevent nose dip and throttle drop on controller start-up
    if(initialize)
    {
        thetaStart = theta;
        throttleStart = THROTTLE_START_PRESET;
    }


    // Thrust control
    float velErr = velDes - vel;
    float throttleRequest = KP_T * velErr + KI_T * integralT + throttleStart;
    throttleRequest = clampf(throttleRequest, THROTTLE_MIN, THROTTLE_MAX);

    if(throttleRequest > THROTTLE_MIN && throttleRequest < THROTTLE_MAX)
        integralT += AP_DISCRETIZATION_TIME_CC * velErr;


    // Altitude control
    float zErr = z - zDes;
    float thetaDes = KP_Z * zErr + KI_Z * integralZ + thetaStart;
    thetaDes = clampf(thetaDes, -THETA_MAX, THETA_MAX);

    if(thetaDes > -THETA_MAX && thetaDes < THETA_MAX)
        integralZ += AP_DISCRETIZATION_TIME_CC * zErr;

    

    // Rate control
    float thetaErr = thetaDes - theta;
    float phiErr = phiDes - phi;

    float thetaDotDes = KP_THETA_RATE * thetaErr;
    float phiDotDes = KP_PHI_RATE * phiErr;
    float clampedVel = fmaxf(vel, VEL_MIN_CLAMP);
    float psiDotDes = (ACCEL_DUE_GRAV / clampedVel) * tanf(phiDes) * cosf(thetaDes);

    float eulRateVect[3] = {phiDotDes, thetaDotDes, psiDotDes};

    float sphi = sinf(phi);
    float cphi = cosf(phi);
    float stheta = sinf(theta);
    float ctheta = cosf(theta);
    float transformRatesMatrix[9] = {1,    0,   -stheta,
                                     0,  cphi, sphi*ctheta,
                                     0, -sphi, cphi*ctheta};
    
    float bodyRateVect[3];
    mat_op_err_enum rateVectTransformCallback = mat_mul(transformRatesMatrix, eulRateVect, bodyRateVect, 3, 3, 3, 1);
    if(rateVectTransformCallback != MATH_ERR_OK)
        return AP_MAKE_ERR(AP_SWC_ID, AP_ERR_ANGULAR_RATE, rateVectTransformCallback);

    float pDes = bodyRateVect[0];
    float qDes = bodyRateVect[1];
    float rDes = bodyRateVect[2];


    // Control surface control
    float pErr = pDes - p;
    float qErr = q - qDes;
    float rErr = r - rDes;

    float aileronRequest = KP_ROLL_RATE * pErr + KI_ROLL_RATE * integralP;
    aileronRequest = clampf(aileronRequest, -AILERON_DEFLECTION_MAX, AILERON_DEFLECTION_MAX);
    if(aileronRequest < AILERON_DEFLECTION_MAX && aileronRequest > -AILERON_DEFLECTION_MAX)
        integralP += pErr * AP_DISCRETIZATION_TIME_CC;

    float elevatorRequest = KP_PITCH_RATE * qErr + KI_PITCH_RATE * integralQ;
    elevatorRequest = clampf(elevatorRequest, -ELEVATOR_DEFLECTION_MAX, ELEVATOR_DEFLECTION_MAX);
    if(elevatorRequest < ELEVATOR_DEFLECTION_MAX && elevatorRequest > -ELEVATOR_DEFLECTION_MAX)
        integralQ += qErr * AP_DISCRETIZATION_TIME_CC;

    float rudderRequest = KP_YAW_RATE * rErr + KI_YAW_RATE * integralR;
    rudderRequest = clampf(rudderRequest, -RUDDER_DEFLECTION_MAX, RUDDER_DEFLECTION_MAX);
    if(rudderRequest < RUDDER_DEFLECTION_MAX && rudderRequest > -RUDDER_DEFLECTION_MAX)
        integralR += rErr * AP_DISCRETIZATION_TIME_CC;

    
    controlVect[0] = aileronRequest;
    controlVect[1] = elevatorRequest;
    controlVect[2] = rudderRequest;
    controlVect[3] = throttleRequest;

    return AP_ERR_OK;
}