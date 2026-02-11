#include "autopilot_suite.h"

// wrap angle to pi
inline float wrap_to_pi(float angle)
{
    angle = fmodf(angle + (float)MAT_OPS_PI, 2.0f * (float)MAT_OPS_PI);
    if (angle < 0.0f)
        angle += 2.0f * (float)MAT_OPS_PI;
    return angle - (float)MAT_OPS_PI;
}

static inline float clampf(float x, float lo, float hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

// Small vector dim versions of commonly used functions to avoid general matops function overhead where necessary
static inline float dot2(const float a[2], const float b[2])
{
    return (a[0]*b[0] + a[1]*b[1]);
}

static inline float smallnorm2(const float v[2])
{
    return sqrtf(v[0]*v[0] + v[1]*v[1]);
}

static inline void add2(const float a[2], const float b[2], float out[2])
{
    out[0] = a[0] + b[0];
    out[1] = a[1] + b[1];
    return;
}
static inline void sub2(const float a[2], const float b[2], float out[2])
{
    out[0] = a[0] - b[0];
    out[1] = a[1] - b[1];
    return;
}


// low level controller cascade swc
ap_err_t cascade_controller(
                const float phiDes, 
                const float velDes, 
                const float zDes, 
                const float *stateVect,
                const float *gyroRates,
                float *controlVect,
                bool initialize)
{
    if (!phiDes || !velDes || !stateVect || !gyroRates || !controlVect)
        return EHS_MAKE_ERR(AP_SWC_CC_ID, AP_ERR_NULL_PTR, ERR_LOW_STAGE_NOT_APPLICABLE);

    
    static float integralT, integralZ, integralP, integralQ, integralR;
    static float thetaStart, throttleStart;
    if (initialize)
    {
        integralT = 0.0f;
        integralZ = 0.0f;
        integralP = 0.0f;
        integralQ = 0.0f;
        integralR = 0.0f;
    }


    // Unpack inputs
    float z = stateVect[2];
    
    float velVector[3] = {stateVect[3],stateVect[4], stateVect[5]};
    float vel;
    mat_op_err_enum velNormCallback = norm2(velVector, &vel, 3);
    if (velNormCallback != MATH_ERR_OK) 
        return EHS_MAKE_ERR(AP_SWC_CC_ID, AP_ERR_VEL_NORM, velNormCallback);

    float p = gyroRates[0];
    float q = gyroRates[1];
    float r = gyroRates[2];

    float phi;
    float theta;
    float psi;
    float quat[4] = {stateVect[13], stateVect[14], stateVect[15], stateVect[16]};
    mat_op_err_enum quat2EulCallback = quat_to_eul(quat, &phi, &theta, &psi);
    if(quat2EulCallback != MATH_ERR_OK)
        return EHS_MAKE_ERR(AP_SWC_CC_ID, AP_ERR_QUAT_TO_EUL_CONVERSION, quat2EulCallback);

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
        return EHS_MAKE_ERR(AP_SWC_CC_ID, AP_ERR_ANGULAR_RATE, rateVectTransformCallback);

    float pDes = clampf(bodyRateVect[0], -ROLL_RATE_MAX, ROLL_RATE_MAX);
    float qDes = clampf(bodyRateVect[1], -PITCH_RATE_MAX, PITCH_RATE_MAX);
    float rDes = clampf(bodyRateVect[2], -YAW_RATE_MAX, YAW_RATE_MAX);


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

    return EHS_MAKE_ERR(AP_SWC_CC_ID, AP_ERR_OK, ERR_LOW_STAGE_NOT_APPLICABLE);
}


// guidance SWC
ap_err_t L1_guidance(
                const float *posVect,
                const float *velVect,
                const wp_segment *segments,
                const size_t numSegments,
                float *phiDes,
                float *velDes,
                float *zDes,
                bool initialize)
{
    mat_op_err_enum merr;
    if (!posVect || !velVect || !segments || !velDes || !phiDes || !zDes)
        return EHS_MAKE_ERR(AP_SWC_L1_ID, AP_ERR_NULL_PTR, ERR_LOW_STAGE_NOT_APPLICABLE);

    
    static size_t segmentIdx;
    static float turns;
    static float phiSpan;
    static float prevBearing;
    if(initialize)
    {
        segmentIdx = 0;
        turns = 0;
        phiSpan = 0;
        prevBearing = PREV_BEARING_DEINITIALIZE;
    }
    
  
    // Unpack segment parameters for current segment
    const wp_segment *currentSegment = NULL;

    if (segmentIdx < numSegments)
    {
        currentSegment = &segments[segmentIdx];
    }
    else
    {
        return EHS_MAKE_ERR(AP_SWC_L1_ID, AP_ERR_GUIDANCE_END_REQUEST, ERR_LOW_STAGE_NOT_APPLICABLE);
    }


    const float *p0 = currentSegment->startPoint;
    const float z0 = currentSegment->startAlt;
    const float *p1 = currentSegment->endPoint;
    const float z1 = currentSegment->endAlt;
    const float threshold = currentSegment->threshold;
    const float *centerPoint = currentSegment->centerPoint;
    const int8_t loitDir = currentSegment->loitDir;
    *velDes = currentSegment->desiredVel;
    const float radius = currentSegment->radius;
    const float numTurns = currentSegment->numTurns;
    const l1_segment_mode mode = currentSegment->mode;



    // Unpacking position and velocity information in NE plane
    float groundVel[2];
    groundVel[0] = velVect[0];
    groundVel[1] = velVect[1];
    float groundVelVal = smallnorm2(groundVel);
    groundVelVal = fmaxf(groundVelVal, VEL_MIN_CLAMP);

    float groundPos[2];
    groundPos[0] = posVect[0];
    groundPos[1] = posVect[1];
    

    switch (mode)
    {

    // Line guidance
    case L1_LINE:
    {
        float d[2];
        //d = p1 - p0, -> line segment direction vector
        //merr = mat_addsub(p1, p0, d, 2, 1, -1);
        sub2(p1, p0, d);

        // v = p - p0, -> diff between current pos and segment start pos
        float v[2];
        //merr = mat_addsub(groundPos, p0, v, 2, 1, -1);
        sub2(groundPos, p0, v);

        // e = p1 - p, -> diff between segment end pos and current pos
        float e[2];
        //merr = mat_addsub(p1, groundPos, e, 2, 1, -1);
        sub2(p1, groundPos, e);


        float eNorm = smallnorm2(e);
        //merr = norm2(e, &eNorm, 2);

        if(eNorm < threshold)
        {
            segmentIdx += 1;
            if(segmentIdx >= numSegments)
                return EHS_MAKE_ERR(AP_SWC_L1_ID, AP_ERR_GUIDANCE_END_REQUEST, ERR_LOW_STAGE_NOT_APPLICABLE);
        }
        
        // Calculate L1 distance
        float qL = Q_L_LINE;
        float L1 = qL * groundVelVal;

        // Do L1 calculations
        float t;
        //merr = dot_prod(v, d, &dotv, 2, 2);
        float dotv = dot2(v,d);
        //merr = dot_prod(d, d, &dotv, 2, 2);
        float dotd = dot2(d,d);
        //merr = norm2(d, &normd, 2);
        float normd = smallnorm2(d);
        

        // project v onto d and calculate progress param t for closest line on segment
        t = dotv / dotd;
        t = clampf(t, 0, 1); // clamp to line

        float pClosest[2];
        float dScaled[2];
        merr = mat_scale(d, t, dScaled, 2, 1);

        
        // p_closest = p0 + t_clamped * d
        add2(p0, dScaled, pClosest);
        //merr = mat_addsub(p0, dScaled, pClosest, 2, 1, 1);

        float closestDistVect[2];
        sub2(pClosest, groundPos, closestDistVect);
        //merr = mat_addsub(pClosest, groundPos, closestDistVect, 2, 1, -1);
        
        float closestDist = smallnorm2(closestDistVect);
        //merr = norm2(closestDistVect, &closestDist, 2);

        float L1UnitVector[2];
        merr = norm_vec(d, L1UnitVector, 2, 2);

        float lookaheadDist;
        if (closestDist <= L1)
            lookaheadDist = sqrtf(L1*L1 - closestDist * closestDist);
        else
            lookaheadDist = 0;
        
        float LVect[2];
        merr = mat_scale(L1UnitVector, lookaheadDist, LVect, 2, 1);

        float pGoal[2];
        add2(pClosest, LVect, pGoal);
        //merr = mat_addsub(pClosest, LVect, pGoal, 2, 1, 1);
        
        float diff_pGoalp0[2];
        sub2(pGoal, p0, diff_pGoalp0);
        //merr = mat_addsub(pGoal, p0, diff_pGoalp0, 2, 1, -1);

        float norm_diff_pGoalp0 = smallnorm2(diff_pGoalp0);
        //merr = norm2(diff_pGoalp0, &norm_diff_pGoalp0, 2);

        if(norm_diff_pGoalp0 > normd) // cap goal point to end of segment
        {
            pGoal[0] = p1[0];
            pGoal[1] = p1[1];
        }

        float trackError[2];
        sub2(groundPos, pGoal, trackError);
        //merr = mat_addsub(groundPos, pGoal, trackError, 2, 1, -1);

        float normTrackError = smallnorm2(trackError);
        //merr = norm2(trackError, &normTrackError, 2);

        float sinEtaTempVal = -(groundVel[0]*trackError[1] - groundVel[1]*trackError[0]) / (normTrackError*groundVelVal);
        float sinEta = clampf(sinEtaTempVal, -1, 1);    // sinEta for aRef
        *zDes = z0 + (z1 - z0) * t;     // interpolate alt on segment based on clamped progress t

        // Core L1 guidance calculations
        float aRef = K_L * groundVelVal / qL * sinEta;
        *phiDes = clampf(atan2f(aRef, ACCEL_DUE_GRAV), -PHI_MAX, PHI_MAX);
        
        break;
    }

    // Arc transition gudance
    case L1_ARC_TRANSITION:{

        float e[2];
        // e = p1 - p
        sub2(p1, groundPos, e);
        //merr = mat_addsub(p1, groundPos, e, 2, 1, -1);
            
        float eNorm = smallnorm2(e);
        //merr = norm2(e, &eNorm, 2);

        if(eNorm < threshold)
        {
            segmentIdx += 1;
            if(segmentIdx >= numSegments)
                return EHS_MAKE_ERR(AP_SWC_L1_ID, AP_ERR_GUIDANCE_END_REQUEST, ERR_LOW_STAGE_NOT_APPLICABLE);
        }
        

        float T1[2], T2[2];
        T1[0] = p0[0];
        T1[1] = p0[1];
        T2[0] = p1[0];
        T2[1] = p1[1];

        // Calculate L1 distance
        float qL = Q_L_ARC;
        float L1 = qL * groundVelVal;

        // Minimum radius check
        float d[2];
        // d = C - p, center minus plane position
        sub2(centerPoint, groundPos, d);
        //merr = mat_addsub(centerPoint, groundPos, d, 2, 1, -1);
        float dNorm = smallnorm2(d);
        //merr = norm2(d, &dNorm, 2);

        float crossTrackErr = dNorm - radius;
        float absCrossTrackErr = fabsf(crossTrackErr);

        if((L1 > radius) && (absCrossTrackErr <= L1))
        {
            L1 = fmaxf(absCrossTrackErr, radius);
            qL = L1 / fmaxf(groundVelVal, VEL_MIN_CLAMP);
        }

        float rPrime[2];
        sub2(groundPos, centerPoint, rPrime);
        //merr = mat_addsub(groundPos, centerPoint, rPrime, 2, 1, -1);

        float rHat[2];
        merr = norm_vec(rPrime, rHat, 2, 2);

        float rHatScaled[2];
        merr = mat_scale(rHat, radius, rHatScaled, 2, 1);

        float pClosest[2];
        add2(centerPoint, rHatScaled, pClosest);
        //merr = mat_addsub(centerPoint, rHatScaled, pClosest, 2, 1, 1);

        float t1c[2], t2c[2];
        sub2(T1, centerPoint, t1c);
        //merr = mat_addsub(T1, centerPoint, t1c, 2, 1, -1);

        sub2(T2, centerPoint, t2c);
        //merr = mat_addsub(T2, centerPoint, t2c, 2, 1, -1);

        float dot_t1c_t2c = dot2(t1c, t2c);
        //merr = dot_prod(t1c, t2c, &dot_t1c_t2c, 2, 2);
        
        float norm_t1c = smallnorm2(t1c);
        float norm_t2c = smallnorm2(t2c);
        //merr = norm2(t1c, &norm_t1c, 2);

        //merr = norm2(t2c, &norm_t2c, 2);

        float phiTotal;
        phiTotal = acosf(dot_t1c_t2c / (norm_t1c * norm_t2c));


        float diff_pClosest_centerPoint[2];
        // pClosest - centerPoint
        sub2(pClosest, centerPoint, diff_pClosest_centerPoint);
        //merr = mat_addsub(pClosest, centerPoint, diff_pClosest_centerPoint, 2, 1, -1);

        float dot_t1c_diff_pClosest_centerPoint = dot2(t1c, diff_pClosest_centerPoint);
        // dot(t1c, pClosest - centerPoint)
        //merr = dot_prod(t1c, diff_pClosest_centerPoint, &dot_t1c_diff_pClosest_centerPoint, 2, 2);
        
        float norm_diff_pClosest_centerPoint = smallnorm2(diff_pClosest_centerPoint);
        // ||pClosest - centerPoint||
        //merr = norm2(diff_pClosest_centerPoint, &norm_diff_pClosest_centerPoint, 2);

        
        float phiClosest; // angle spanned by closest point on arc
        phiClosest = acosf(dot_t1c_diff_pClosest_centerPoint / (norm_t1c * norm_diff_pClosest_centerPoint));

        // Calculating desired centripetal acceleration parameters
        float chi = atan2f(groundVel[1], groundVel[0]);
        float chiD = atan2f(d[1], d[0]);
        float cosGammaArg = (L1*L1 + dNorm*dNorm - radius*radius) / (2*L1*dNorm);
        float cosGamma = clampf(cosGammaArg, -1, 1);
        float gamma = acosf(cosGamma);
        float chiL = wrap_to_pi(chiD - loitDir*gamma);
        float eta = clampf(wrap_to_pi(chiL - chi), -0.5*MAT_OPS_PI, 0.5*MAT_OPS_PI);
        float sinEta = sinf(eta);
        *zDes = z0 + (z1 - z0) * (phiClosest / phiTotal);

        // Core L1 guidance calculations
        float aRef = K_L * groundVelVal / qL * sinEta;
        *phiDes = clampf(atan2f(aRef, ACCEL_DUE_GRAV), -PHI_MAX, PHI_MAX);
        break;
    }

    // Loiter orbit guidance
    case L1_LOITER:{

        float e[2];
        // e = p1 - p
        sub2(p1, groundPos, e);
        //merr = mat_addsub(p1, groundPos, e, 2, 1, -1);
        
        float eNorm = smallnorm2(e);
        //merr = norm2(e, &eNorm, 2);

        //float phiTurns = 2 * MAT_OPS_PI * numTurns;

        if(eNorm < threshold && turns >= numTurns)
        {
            segmentIdx += 1;
            phiSpan = 0;
            turns = 0;
            prevBearing = PREV_BEARING_DEINITIALIZE;
            if(segmentIdx >= numSegments)
                return EHS_MAKE_ERR(AP_SWC_L1_ID, AP_ERR_GUIDANCE_END_REQUEST, ERR_LOW_STAGE_NOT_APPLICABLE); 
        }

        float T1[2], T2[2];
        T1[0] = p0[0];
        T1[1] = p0[1];
        T2[0] = p1[0];
        T2[1] = p1[1];

        // Calculate L1 distance
        float qL = Q_L_ARC;
        float L1 = qL * groundVelVal;

        // Minimum radius check
        float d[2];
        // d = C - p, center minus plane position
        sub2(centerPoint, groundPos, d);
        //merr = mat_addsub(centerPoint, groundPos, d, 2, 1, -1);

        float dNorm = smallnorm2(d);
        //merr = norm2(d, &dNorm, 2);

        float crossTrackErr = dNorm - radius;
        float absCrossTrackErr = fabsf(crossTrackErr);

        if((L1 > radius) && (absCrossTrackErr <= L1))
        {
            L1 = fmaxf(absCrossTrackErr, radius);
            qL = L1 / fmaxf(groundVelVal, VEL_MIN_CLAMP);
        }

        float rPrime[2];
        sub2(groundPos, centerPoint, rPrime);
        //merr = mat_addsub(groundPos, centerPoint, rPrime, 2, 1, -1);

        float rHat[2];
        merr = norm_vec(rPrime, rHat, 2, 2);

        float rHatScaled[2];
        merr = mat_scale(rHat, radius, rHatScaled, 2, 1);

        float pClosest[2];
        add2(centerPoint, rHatScaled, pClosest);
        //merr = mat_addsub(centerPoint, rHatScaled, pClosest, 2, 1, 1);

        float delta_pClosest[2];
        // deltaP_c = p_c - c;
        sub2(pClosest, centerPoint, delta_pClosest);
        //merr = mat_addsub(pClosest, centerPoint, delta_pClosest, 2, 1, -1);

        if(prevBearing == PREV_BEARING_DEINITIALIZE)
            prevBearing = atan2f(delta_pClosest[1], delta_pClosest[0]);

        float currBearing = atan2f(delta_pClosest[1], delta_pClosest[0]);
        float deltaPhi = currBearing - prevBearing;

        // wrap to (-pi, pi]
        if(deltaPhi > MAT_OPS_PI)
            deltaPhi -= 2*MAT_OPS_PI;
        if(deltaPhi <= -MAT_OPS_PI)
            deltaPhi += 2*MAT_OPS_PI;

        phiSpan += deltaPhi;
        prevBearing = currBearing;

        turns = fabsf(phiSpan) / (2*MAT_OPS_PI);


        float chi = atan2f(groundVel[1], groundVel[0]);
        float chiD = atan2f(d[1], d[0]);
        float cosGammaArg = (L1*L1 + dNorm*dNorm - radius*radius) / (2*L1*dNorm);
        float cosGamma = clampf(cosGammaArg, -1, 1);
        float gamma = acosf(cosGamma);
        float chiL = wrap_to_pi(chiD - loitDir*gamma);
        float eta = clampf(wrap_to_pi(chiL - chi), -0.5*MAT_OPS_PI, 0.5*MAT_OPS_PI);
        float sinEta = sinf(eta);
        *zDes = z0;

        // Core L1 guidance calculations
        float aRef = K_L * groundVelVal / qL * sinEta;
        *phiDes = clampf(atan2f(aRef, ACCEL_DUE_GRAV), -PHI_MAX, PHI_MAX);
        break;
    }

    default:
    {
        return EHS_MAKE_ERR(AP_SWC_L1_ID, AP_ERR_BAD_SEGMENT_LABEL, ERR_LOW_STAGE_NOT_APPLICABLE);
    }

}

    return EHS_MAKE_ERR(AP_SWC_L1_ID, AP_ERR_OK, ERR_LOW_STAGE_NOT_APPLICABLE);
}