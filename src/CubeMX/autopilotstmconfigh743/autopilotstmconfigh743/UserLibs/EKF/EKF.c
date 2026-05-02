#include "EKF.h"
#define DWT_CYCCNT (*(volatile uint32_t*)0xE0001004)


float x0[EKF_NUM_NOM_STATES] = {0};
float S0[EKF_NUM_ERR_STATES * EKF_NUM_ERR_STATES] = {0};

// conventions:
// every covariance matrix (process or measurement noise) is set up as the root covariance matrix, except the gps measurement


/* Covariance matrices */
const float rootR_baro = sqrtf(74.276818559999995f);

const float rootR_mag[EKF_MAG_MEAS_DIM] = {
   sqrtf(0.001453300000000f),
   sqrtf(0.001088600000000f),
   sqrtf(0.000929920000000f)
};


/* Covariance roots */
/* Covariance matrices */
const float Q12[Q12_NUM_NON_ZERO_ELEMENTS] = {
   0.0000400f,
   0.0060000f,
  -1.1921000e-07f,
   0.0000383f,
   0.0057446f,
  -1.1921000e-07f,
   0.0000387f,
   0.0058095f,
  -1.1921000e-07f,
   0.0034641f,
  -1.1921000e-07f,
   0.0033166f,
  -1.1921000e-07f,
   0.0033541f,
  -1.1921000e-07f,
   0.0000270f,
  -0.0000009f,
   0.0000295f,
  -0.0000008f,
   0.0000355f,
  -0.0000006f,
   0.0002449f,
   0.0002646f,
   0.0003317f,
   0.0000693f,
   0.0000669f,
   0.0000673f,
   0.0000693f,
   0.0000669f,
   0.0000673f,
   0.0031623f
};

const uint8_t Q12rowIdx[Q12_NUM_NON_ZERO_ELEMENTS] = {
     0,
     0,
     0,
     1,
     1,
     1,
     2,
     2,
     2,
     3,
     3,
     4,
     4,
     5,
     5,
     6,
     6,
     7,
     7,
     8,
     8,
     9,
    10,
    11,
    12,
    13,
    14,
    15,
    16,
    17,
    18
};

const uint8_t Q12colIdx[Q12_NUM_NON_ZERO_ELEMENTS] = {
     0,
     3,
     9,
     1,
     4,
    10,
     2,
     5,
    11,
     3,
     9,
     4,
    10,
     5,
    11,
     6,
    12,
     7,
    13,
     8,
    14,
     9,
    10,
    11,
    12,
    13,
    14,
    15,
    16,
    17,
    18
};




/* System jacobians */
// column index of element in value array Fn
const uint8_t Fn_col[EKF_FN_NON_ZERO_ELEMENTS] = 
{
    0,3, 1,4, 2,5, 3,8, 4,8, 5,8, 6, 7,8, 8 
};
// starting indexes of row in value array Fn
const uint8_t rowPtrFn[9] = {
        0, 2, 4, 6, 8, 10, 12, 13, 15
};
// number of nonzeros in row i of Fb
const uint8_t rowLenFn[9] = {
        2, 2, 2, 2, 2, 2, 1, 2, 1
};

// column index of element in value array Fb
const uint8_t Fb_col[EKF_FB_NON_ZERO_ELEMENTS] = 
{
    0,1,2,3,4, 0,1,2,3,4, 0,1,2,3,4, 0,1,3, 1,4, 0,5
};
// starting indexes of row in value array Fb
const uint8_t rowPtrFb[6] = {
        0, 5, 10, 15, 18, 20
};
// number of nonzeros in row i of Fb
const uint8_t rowLenFb[6] = {
        5, 5, 5, 3, 2, 2
};


/* Measurement jacobians */
// column index of element in value array Hmag
const uint8_t Hmag_col[EKF_HMAG_NON_ZERO_ELEMENTS] = 
{
    7,8,15, 6,8,16, 6,7,17
};
// starting indexes of row in value array Hmag
const uint8_t rowPtrHmag[3] = {
    0, 3, 6
};
// number of nonzeros in row i of Hmag
const uint8_t rowLenHmag[3] = {
        3, 3, 3
};


/* Statics */
static inline void EKF_get_sys_jacobian(const float *x_hat0,
                                        const float *IMUMeasurements,
                                        const EKF_AttitudeCache *cache,
                                        float *Fn,
                                        float *Fb);

static inline void EKF_get_mag_jacobian(const float *x_hat0,
                                        const EKF_AttitudeCache *attitudeTermCache,
                                        float *Hmag);

static inline void EKF_prior_update_xhat(const float *x_hat0,
                                         const float *IMUMeasurements,
                                         const EKF_AttitudeCache *cache,
                                         float *x_hat);

static inline void EKF_precompute_attitude_cache(const float *x_hat0, 
                                                 EKF_AttitudeCache *c);



                                 



// SR EKF
static inline EKF_status_enum EKF_SR_update_GPS_P(const float *x_hat0,
                                                  const float *r,
                                                  const float *R_GPS_P,
                                                  const float *S0,
                                                  float *x_hatNew,
                                                  float *SNew);

static inline EKF_status_enum EKF_SR_update_GPS_P_2D(const float *x_hat0,
													 const float *S0,
													 const float *r,
													 const float *R_GPS_P,
													 float *x_hatNew,
													 float *SNew);
                                        
static inline EKF_status_enum EKF_SR_update_GPS_V(const float *x_hat0,
                                                  const float *r,
                                                  const float *R_GPS_P,
                                                  const float *S0,
                                                  float *x_hatNew,
                                                  float *SNew);

static inline EKF_status_enum EKF_SR_update_GPS_V_2D(const float *x_hat0,
													 const float *r,
													 const float *R_GPS_P,
													 const float *S0,
													 float *x_hatNew,
													 float *SNew);

static inline EKF_status_enum EKF_SR_update_mag(const float *x_hat0,
                                                const float *S0,
                                                const float *r,
                                                const EKF_AttitudeCache *AttitudeCache,
                                                const float *rootR_mag,
                                                float *x_hatNew,
                                                float *SNew);
                                                  
static inline EKF_status_enum EKF_SR_update_baro(const float *x_hat0,
                                                 const float *S0,
                                                 const float *r,
                                                 const float *rootR_baro,
                                                 float *x_hatNew,
                                                 float *SNew);

static inline void EKF_get_model_measurements_SR(const float *x_hat0,
                                                const EKF_measurement_SR *singleMeasurement,
                                                const EKF_AttitudeCache *attitudeTermCache,
                                                float *y_hat);                                                

static inline void update_states_SR(const float *x_hat0,
                                    const float *r,
                                    const float *B,
                                    float *x_hatNew,
                                    const size_t measDim,
                                    const size_t Bdim);

static inline void propagate_cov_SR(float *B,
                                    const size_t Brows,
                                    const size_t Bcols,
                                    const size_t nz_row_start,
                                    const size_t nz_row_end,
                                    const size_t nz_col_start,
                                    const size_t nz_col_end);






static inline void EKF_get_sys_jacobian(const float *x_hat0,
                                        const float *IMUMeasurements,
                                        const EKF_AttitudeCache *cache,
                                        float *Fn,
                                        float *Fb)
{

    // NOTE: this function outputs the values of the system jacobian
    //       The jacobian is partitioned as explained below.
    //
    // The partition used is as follows:
    //
    // Fn(9x9)      |     Fb(9x10)
    //--------------+--------------
    // 0(10x9)      |     I(10x10)
    //
    // Only Fn and Fb are returned in row array form contatining non-zero elements

    /* Precomputing like terms */
    const float dt = EKF_DISC_PERIOD;

    // bias corrected accelerometer measurements on x y and z axes
    float fc1 = (IMUMeasurements[ACCEL_X] - x_hat0[EKF_BA_X]);
    float fc2 = (IMUMeasurements[ACCEL_Y] - x_hat0[EKF_BA_Y]);
    float fc3 = (IMUMeasurements[ACCEL_Z] - x_hat0[EKF_BA_Z]);

    float r11dt = cache->r11*dt;
    float r12dt = cache->r12*dt;
    float r13dt = cache->r13*dt;
    float r21dt = cache->r21*dt;
    float r22dt = cache->r22*dt;
    float r23dt = cache->r23*dt;
    float r31dt = cache->r31*dt;
    float r32dt = cache->r32*dt;
    float r33dt = cache->r33*dt;

    // bias corrected gyroscope readings (pre-scaling by deltaT to save compute)
    float dtomegac1 = (IMUMeasurements[GYRO_X] - x_hat0[EKF_BG_X])*dt;
    float dtomegac2 = (IMUMeasurements[GYRO_Y] - x_hat0[EKF_BG_Y])*dt;
    float dtomegac3 = (IMUMeasurements[GYRO_Z] - x_hat0[EKF_BG_Z])*dt;

    float fc2r13dt = fc2*r13dt;
    float fc3r12dt = fc3*r12dt;
    float fc1r23dt = fc1*r23dt;
    float fc2r23dt = fc2*r23dt;
    float fc3r22dt = fc3*r22dt;
    float fc2r33dt = fc2*r33dt;
    float fc3r32dt = fc3*r32dt;
    float fc1r13dt = fc1*r13dt;
    float fc3r11dt = fc3*r11dt;
    float fc1r12dt = fc1*r12dt;
    float fc2r11dt = fc2*r11dt;
    float fc3r21dt = fc3*r21dt;
    float fc1r22dt = fc1*r22dt;
    float fc2r21dt = fc2*r21dt;
    float fc1r33dt = fc1*r33dt;
    float fc3r31dt = fc3*r31dt;
    float fc1r32dt = fc1*r32dt;
    float fc2r31dt = fc2*r31dt;


    /* Assembling output arrays */
    // non-zero elements of Fn in row array
    float FnBuff[EKF_FN_NON_ZERO_ELEMENTS] = 
    {
        1.0f,
        dt,
        1.0f,
        dt,
        1.0f,
        dt,
        1.0f,
        (fc2r13dt - fc3r12dt),
        1.0f,
        (fc2r23dt - fc3r22dt),
        1.0f,
        (fc2r33dt - fc3r32dt),
        1.0f,
        1.0f,
        -dtomegac3,
        dtomegac2 + 1.0f
    };
    memcpy(Fn, FnBuff, sizeof(FnBuff));

    // non-zero elements of Fb in row array
    float FbBuff[EKF_FB_NON_ZERO_ELEMENTS] = 
    {
                -(fc1r13dt - fc3r11dt),
                (fc1r12dt - fc2r11dt),
                -r11dt,
                -r12dt,
                -r13dt,
                -(fc1r23dt - fc3r21dt),
                (fc1r22dt - fc2r21dt),
                -r21dt,
                -r22dt,
                -r23dt,
                -(fc1r33dt - fc3r31dt),
                 (fc1r32dt - fc2r31dt),
                -r31dt,
                -r32dt,
                -r33dt,
             dtomegac3,
            -dtomegac2,
                    -dt,
             dtomegac1,
                    -dt,
            -dtomegac1,
                    -dt
    };
    memcpy(Fb, FbBuff, sizeof(FbBuff));

    return;
}

static inline void EKF_prior_update_xhat(const float *x_hat0,
                                         const float *IMUMeasurements,
                                         const EKF_AttitudeCache *cache,
                                         float *x_hat)
{
    // This function performs the prior update of the nominal states
    // Only navigational states (position, velocity, quaternion or 0...9) are updated
    // Biases are modelled as random walk and thus are not updated explicitly in this stage

    const float dt = EKF_DISC_PERIOD;
    const float g[3] = {0.0f, 0.0f, 9.81f};
    mat_op_err_enum merr;

    /* Position update */
    // \dot{p} = v
    for(size_t i = EKF_POS_X; i < EKF_POS_Z + 1; i++)
        x_hat[i] = x_hat0[i] + x_hat0[i + EKF_VEL_X]*dt;

    /* Velocity update */
    // \dot{v} = R_body^NED(q) * (f_meas - b_a) + g
    float fc[3] = {(IMUMeasurements[ACCEL_X] - x_hat0[EKF_BA_X]),
                   (IMUMeasurements[ACCEL_Y] - x_hat0[EKF_BA_Y]),
                   (IMUMeasurements[ACCEL_Z] - x_hat0[EKF_BA_Z])};

    float r11 = cache->r11;
    float r12 = cache->r12;
    float r13 = cache->r13;
    float r21 = cache->r21;
    float r22 = cache->r22;
    float r23 = cache->r23;
    float r31 = cache->r31;
    float r32 = cache->r32;
    float r33 = cache->r33;

    float R[9] = {r11, r12, r13,
                  r21, r22, r23,
                  r31, r32, r33};

    float rot_fc[3];
    merr = mat_mul(R, fc, rot_fc, 3, 3, 3, 1);

    float vdot[3];
    for(size_t i = 0; i < 3; i++)
    {
        vdot[i] = rot_fc[i] + g[i];
        x_hat[i+EKF_VEL_X] = x_hat0[i+EKF_VEL_X] + vdot[i]*dt;
    }

    /* Quaternion update */
    float q0 = x_hat0[EKF_Q_0];
    float q1 = x_hat0[EKF_Q_1];
    float q2 = x_hat0[EKF_Q_2];
    float q3 = x_hat0[EKF_Q_3];
    float q[4] = {q0, q1, q2, q3};

    float halfOmegac1 = 0.5f*(IMUMeasurements[GYRO_X] - x_hat0[EKF_BG_X]);
    float halfOmegac2 = 0.5f*(IMUMeasurements[GYRO_Y] - x_hat0[EKF_BG_Y]);
    float halfOmegac3 = 0.5f*(IMUMeasurements[GYRO_Z] - x_hat0[EKF_BG_Z]);

    float halfOmega[16] = { 0.0f, -halfOmegac1, -halfOmegac2, -halfOmegac3,
                            halfOmegac1, 0.0f, halfOmegac3, -halfOmegac2,
                            halfOmegac2, -halfOmegac3, 0.0f, halfOmegac1,
                            halfOmegac3, halfOmegac2, -halfOmegac1, 0.0f};

    float qdot[4];
    float qNew[4];
    merr = mat_mul(halfOmega, q, qdot, 4, 4, 4, 1);
    for(size_t i = 0; i < 4; i++)
        qNew[i] = q[i] + qdot[i]*dt;

    float qNormalized[4];
    merr = norm_vec(qNew, qNormalized, 4, 4);
    for(size_t i = 0; i < 4; i++)
        x_hat[i+EKF_Q_0] = qNormalized[i];

    /* Bias update */
    // bias derivatives are 0, holding previous values
    for(size_t i = EKF_BA_X; i < EKF_BB + 1; i++)
        x_hat[i] = x_hat0[i];

    (void)merr;
    
    return;
}

static inline void EKF_precompute_attitude_cache(const float *x_hat0, 
                                                 EKF_AttitudeCache *c)
{

    float q0, q1, q2, q3;

    float q1q1, q2q2, q3q3;
    float q0q1, q0q2, q0q3;
    float q1q2, q1q3, q2q3;

    q0 = x_hat0[EKF_Q_0];
    q1 = x_hat0[EKF_Q_1];
    q2 = x_hat0[EKF_Q_2];
    q3 = x_hat0[EKF_Q_3];

    q1q1 = 2.0f*q1*q1;
    q2q2 = 2.0f*q2*q2;
    q3q3 = 2.0f*q3*q3;

    q0q1 = 2.0f*q0*q1;
    q0q2 = 2.0f*q0*q2;
    q0q3 = 2.0f*q0*q3;

    q1q2 = 2.0f*q1*q2;
    q1q3 = 2.0f*q1*q3;
    q2q3 = 2.0f*q2*q3;

    c->r11 = 1.0f - (q2q2 + q3q3);
    c->r12 = q1q2 - q0q3;
    c->r13 = q1q3 + q0q2;

    c->r21 = q1q2 + q0q3;
    c->r22 = 1.0f - (q1q1 + q3q3);
    c->r23 = q2q3 - q0q1;

    c->r31 = q1q3 - q0q2;
    c->r32 = q2q3 + q0q1;
    c->r33 = 1.0f - (q1q1 + q2q2);

    return;
}


static inline void update_states(const float *x_hat0,
                                 const float *r,
                                 const float *K,
                                 const size_t measDim,
                                 float *x_hatNew)
{
    mat_op_err_enum merr;

    // deltaX = K*r
    // we dont use mat_mul because r is padded to max dimension
    float deltaX[EKF_NUM_ERR_STATES] = {0};
    for (size_t row = 0; row < EKF_NUM_ERR_STATES; row++)
    {
        float acc = 0.0f;
        for (size_t k = 0; k < measDim; k++)
        {
            acc += K[IDX(row, k, measDim)] * r[k];
        }
        deltaX[row] = acc;
    }
       
    // update pos and vel
    for(size_t i = EKF_POS_X; i < EKF_VEL_Z + 1; i++)
        x_hatNew[i] = x_hat0[i] + deltaX[i];
    
    
    // update quaternion
    float qOld[4];
    for(size_t i = 0; i < 4; i++)
        qOld[i] = x_hat0[i + EKF_Q_0];
    
    float qInnov[4];
    qInnov[0] = 1.0f;
    for(size_t i = 1; i < 4; i++)
        qInnov[i] = 0.5f * deltaX[i+5];     // err quat (6:8)
    
    float qNew[4];
    merr = quat_mul(qOld, qInnov, qNew);

    for(size_t i = 0; i < 4; i++)
        x_hatNew[i + EKF_Q_0] = qNew[i];
    
    
    // update biases
    for(size_t i = EKF_BA_X; i < EKF_NUM_NOM_STATES; i++)
        x_hatNew[i] = x_hat0[i] + deltaX[i-1];  // nominal bias states (10:19), bias error states (9:18)
    
    (void)merr;
    return;
}


static inline void EKF_get_mag_jacobian(const float *x_hat0, 
                                        const EKF_AttitudeCache *attitudeTermCache, 
                                        float *Hmag)
{
    float magx = MAG_X;
    float magy = MAG_Y;
    float magz = MAG_Z;

    float r11 = attitudeTermCache->r11;
    float r12 = attitudeTermCache->r12;
    float r13 = attitudeTermCache->r13;
    float r21 = attitudeTermCache->r21;
    float r22 = attitudeTermCache->r22;
    float r23 = attitudeTermCache->r23;
    float r31 = attitudeTermCache->r31;
    float r32 = attitudeTermCache->r32;
    float r33 = attitudeTermCache->r33;

    float magrotx = magx*r11 + magy*r21 + magz*r31;
    float magroty = magx*r12 + magy*r22 + magz*r32;
    float magrotz = magx*r13 + magy*r23 + magz*r33;

    Hmag[0] = -magrotz;
    Hmag[1] =  magroty;
    Hmag[2] =  1.0f;
    Hmag[3] =  magrotz;
    Hmag[4] = -magrotx;
    Hmag[5] =  1.0f;
    Hmag[6] = -magroty;
    Hmag[7] =  magrotx;
    Hmag[8] =  1.0f;
    return;
}






/* SR EKF STUFF */

// general wrapper
EKF_status_enum EKF_wrapper_SR(const bool initialize,
                               const float *x_hat_init,
                               const float *S_init,
                               const float *IMUMeasurements,
                               const EKF_measurement_SR *measurements,
                               const size_t numMeasurements,
                               float *x_hatNew,
                               float *SNew)
{
    // Initialize covariance and state vector
    static float S0[EKF_NUM_ERR_STATES * EKF_NUM_ERR_STATES];
    static float x_hat0[EKF_NUM_NOM_STATES];

    if(initialize)
    {
        memcpy(x_hat0, x_hat_init, sizeof(x_hat0));
        memcpy(S0, S_init, sizeof(S0));
    }


    // do prior estimation and return error if error present
    EKF_status_enum EKFStatusPrior, EKFStatusPosterior;
    EKFStatusPrior = EKF_propagateSR(x_hat0, S0, IMUMeasurements, x_hatNew, SNew);
    if(EKFStatusPrior != EKF_OK)
        return EKFStatusPrior;
    
    memcpy(x_hat0, x_hatNew, sizeof(x_hat0));
    memcpy(S0, SNew, sizeof(S0));

    // if measurements are available do posterior update for all measurements sequentially
    if(numMeasurements > 0)
    {
        for(size_t i = 0; i < numMeasurements; i++)
        {
            const EKF_measurement_SR *singleMeasurement = &measurements[i];
            EKFStatusPosterior = EKF_innovateSR(x_hat0, S0, singleMeasurement, x_hatNew, SNew);
            if(EKFStatusPosterior != EKF_OK)
                return EKFStatusPosterior;
            memcpy(x_hat0, x_hatNew, sizeof(x_hat0));
            memcpy(S0, SNew, sizeof(S0));
        }
    }

    return EKF_OK;
}

//uint32_t start, elapsed;
EKF_status_enum EKF_propagateSR(const float *x_hat0, 
                                const float *S0, 
                                const float *IMUMeasurements, 
                                float *x_hatNew, 
                                float *SNew)
{
    
    EKF_AttitudeCache attitudeTermCache;
    EKF_precompute_attitude_cache(x_hat0, &attitudeTermCache);

    /* State vector update */
    
    EKF_prior_update_xhat(x_hat0, IMUMeasurements, &attitudeTermCache, x_hatNew);


    /* Covariance root propagation */


    // we form a stacked matrix A = [F*S; Q12]
    // we do QR on A to get the R matrix (upper triangular)
    // R is new covariance root SNew
    
    float Fn[EKF_FN_NON_ZERO_ELEMENTS];
    float Fb[EKF_FB_NON_ZERO_ELEMENTS];
    EKF_get_sys_jacobian(x_hat0, IMUMeasurements, &attitudeTermCache, Fn, Fb);


    //start = DWT_CYCCNT;
    float STemp[2*EKF_NUM_ERR_STATES * EKF_NUM_ERR_STATES] = {0};
    //elapsed = DWT_CYCCNT - start;


    // SF1 = Sn*Fn'
    for (size_t i = 0; i < EKF_NUM_NAV_STATES; i++)
    {
        int aStart = rowPtrFn[i];
        int aEnd = aStart + rowLenFn[i];
        for (int a = aStart; a < aEnd; a++)
        {
            int k = Fn_col[a];
            float Fik = Fn[a];
            for (size_t j = 0; j < EKF_NUM_NAV_STATES; j++)
            {
                STemp[IDX(j, i, EKF_NUM_ERR_STATES)] += Fik * S0[IDX(j, k, EKF_NUM_ERR_STATES)];
            }
        }
    }

    // SF1 += Snb * Fb'
    for (size_t i = 0; i < EKF_FB_NUM_ROWS; i++)
    {
        int aStart = rowPtrFb[i];
        int aEnd = rowPtrFb[i] + rowLenFb[i];
        for (int a = aStart; a < aEnd; a++)
        {
            int k = Fb_col[a];
            float Fik = Fb[a];
            for (size_t j = 0; j < EKF_NUM_NAV_STATES; j++)
            {
                STemp[IDX(j, i + EKF_FB_ROW_OFFSET, EKF_NUM_ERR_STATES)] += Fik * S0[IDX(j, k + EKF_NUM_NAV_STATES, EKF_NUM_ERR_STATES)];
            }
        }
    }

    // SF2 = Snb
    for (size_t i = 0; i < EKF_NUM_NAV_STATES; i++)
    {
        for(size_t j = 0; j < EKF_NUM_BIAS_STATES; j++)
        {
            STemp[IDX(i, j + EKF_NUM_NAV_STATES, EKF_NUM_ERR_STATES)] += S0[IDX(i,j + EKF_NUM_NAV_STATES, EKF_NUM_ERR_STATES)];
        }
    }


    // SF3 += SbFb'
    for (size_t i = 0; i < EKF_FB_NUM_ROWS; i++)
    {
        int aStart = rowPtrFb[i];
        int aEnd = rowPtrFb[i] + rowLenFb[i];
        for (int a = aStart; a < aEnd; a++)
        {
            int k = Fb_col[a];
            float Fik = Fb[a];
            for (size_t j = 0; j < EKF_NUM_NAV_STATES; j++)
            {
                STemp[IDX(j + EKF_NUM_NAV_STATES, i + EKF_FB_ROW_OFFSET, EKF_NUM_ERR_STATES)] +=
                Fik * S0[IDX(j + EKF_NUM_NAV_STATES, k + EKF_NUM_NAV_STATES, EKF_NUM_ERR_STATES)];
            }
        }
    }

    // FS4 = Sb
    for(size_t i = 0; i < EKF_NUM_BIAS_STATES; i++)
    {
        for(size_t j = i; j < EKF_NUM_BIAS_STATES; j++)
        {
            STemp[IDX(i + EKF_NUM_NAV_STATES, j + EKF_NUM_NAV_STATES, EKF_NUM_ERR_STATES)] += 
            S0[IDX(i + EKF_NUM_NAV_STATES, j + EKF_NUM_NAV_STATES, EKF_NUM_ERR_STATES)];
        }
    }

    // adding Q12
    for(size_t i = 0; i < Q12_NUM_NON_ZERO_ELEMENTS; i++)
    {
        size_t row = Q12rowIdx[i];
        size_t col = Q12colIdx[i];
        STemp[IDX(row + EKF_NUM_ERR_STATES, col, EKF_NUM_ERR_STATES)] = Q12[i];
    }

    propagate_cov_SR(STemp,
                     2*EKF_NUM_ERR_STATES, 
                     EKF_NUM_ERR_STATES, 
                     0, 
                     2*EKF_NUM_ERR_STATES-1,
                     0,
                     EKF_NUM_ERR_STATES-1);
    
    //mat_op_err_enum merr = qr_givens(STemp, 2*EKF_NUM_ERR_STATES, EKF_NUM_ERR_STATES);
    //(void)merr;

    for(size_t i = 0; i < EKF_NUM_ERR_STATES; i++)
    {
        for(size_t j = i; j < EKF_NUM_ERR_STATES; j++)
        {
            SNew[IDX(i,j,EKF_NUM_ERR_STATES)] = STemp[IDX(i,j,EKF_NUM_ERR_STATES)];
        }
    }


    return EKF_OK;

}

// SR EKF innovation function
EKF_status_enum EKF_innovateSR(const float *x_hat0, 
                               const float *S0,
                               const EKF_measurement_SR *singleMeasurement,
                               float *x_hatNew, 
                               float *SNew)
{

    // unpack measurements into y
    float y[EKF_SR_MAX_MEAS_DIM] = {0};
    size_t dimY = singleMeasurement->dim;
    for(size_t i = 0; i < dimY; i++)
        y[i] = singleMeasurement->y[i];


    // get model measurements
    float y_hat[EKF_SR_MAX_MEAS_DIM] = {0};
    EKF_AttitudeCache attitudeTermCache;
    if(singleMeasurement->measurementType == EKF_SR_MEAS_MAG)
    {
        EKF_precompute_attitude_cache(x_hat0, &attitudeTermCache); // avoid calculating cache if its not a mag update
    }
    EKF_get_model_measurements_SR(x_hat0, singleMeasurement, &attitudeTermCache, y_hat);

    // get residual
    float r[EKF_SR_MAX_MEAS_DIM] = {0};
    for(size_t i = 0; i < dimY; i++)
        r[i] = y[i] - y_hat[i];


    switch(singleMeasurement->measurementType)
    {
        case(EKF_SR_MEAS_GPS_P):
        {
            EKF_status_enum EKFStatus = EKF_SR_update_GPS_P(x_hat0, S0, r, singleMeasurement->R, x_hatNew, SNew);
            return EKFStatus;
        }

        case(EKF_SR_MEAS_GPS_V):
        {
            EKF_status_enum EKFStatus = EKF_SR_update_GPS_V(x_hat0, S0, r, singleMeasurement->R, x_hatNew, SNew);
            return EKFStatus;
        }

        case(EKF_SR_MEAS_GPS_P_2D):
		{
			EKF_status_enum EKFStatus = EKF_SR_update_GPS_P_2D(x_hat0, S0, r, singleMeasurement->R, x_hatNew, SNew);
			return EKFStatus;
		}

		case(EKF_SR_MEAS_GPS_V_2D):
		{
			EKF_status_enum EKFStatus = EKF_SR_update_GPS_V_2D(x_hat0, S0, r, singleMeasurement->R, x_hatNew, SNew);
			return EKFStatus;
		}

        case(EKF_SR_MEAS_MAG):
        {
            EKF_status_enum EKFStatus = EKF_SR_update_mag(x_hat0, S0, r, &attitudeTermCache, singleMeasurement->R, x_hatNew, SNew);
            return EKFStatus;
        }

        case(EKF_SR_MEAS_BARO):
        {
            EKF_status_enum EKFStatus = EKF_SR_update_baro(x_hat0, S0, r, singleMeasurement->R, x_hatNew, SNew);
            return EKFStatus;
        }

        default:
            return EKF_ERR_DEFAULT_IN_INNOVATION;
    }

}


static inline EKF_status_enum EKF_SR_update_GPS_P(const float *x_hat0,
                                                  const float *S0,
                                                  const float *r,
                                                  const float *R_GPS_P,
                                                  float *x_hatNew,
                                                  float *SNew)
{

    // Stacked matrix B
    
    enum { BDIM_GPS_P = EKF_SR_GPS_MEAS_DIM + EKF_NUM_ERR_STATES };
    const size_t Bdim = BDIM_GPS_P; 
    float B[BDIM_GPS_P*BDIM_GPS_P] = {0};

    float rootR[EKF_SR_GPS_MEAS_DIM * EKF_SR_GPS_MEAS_DIM];
    mat_op_err_enum merr = choleskyUpper(R_GPS_P, rootR, EKF_SR_GPS_MEAS_DIM);
    if(merr != MATH_ERR_OK)
        return EKF_ERR_CHOL_FAILED;

    // forms rootR block
    for(size_t i = 0; i < EKF_SR_GPS_MEAS_DIM; i++)
    {
        for(size_t j = i; j < EKF_SR_GPS_MEAS_DIM; j++)
        {
            B[IDX(i, j, Bdim)] = rootR[IDX(i, j, EKF_SR_GPS_MEAS_DIM)];
        }
    }

    // forms rootP * H'  block
    // H' is [eye; 0] so product is S0(:, 1:3).
    // Because S0 is upper triangular, we just need to paste S0(1:3, 1:3)
    for(size_t i = 0; i < EKF_SR_GPS_MEAS_DIM; i++)
    {
        for(size_t j = i; j < EKF_SR_GPS_MEAS_DIM; j++)
        {
            B[IDX(i + EKF_SR_GPS_MEAS_DIM, j, Bdim)] = S0[IDX(i, j, EKF_NUM_ERR_STATES)];
        }
    }

    // forms rootP block
    // we just paste the upper triangle rootP
    for(size_t i = 0; i < EKF_NUM_ERR_STATES; i++)
    {
        for(size_t j = i; j < EKF_NUM_ERR_STATES; j++)
        {
            B[IDX(i + EKF_SR_GPS_MEAS_DIM, j + EKF_SR_GPS_MEAS_DIM, Bdim)] = S0[IDX(i, j, EKF_NUM_ERR_STATES)];
        }
    }

    // this gives the matrix
    // [rootY rootY*K'; 
    //    0   rootPnew (SNew)]
    propagate_cov_SR(B, Bdim, Bdim, EKF_SR_GPS_MEAS_DIM, 2*EKF_SR_GPS_MEAS_DIM - 1, 0, EKF_SR_GPS_MEAS_DIM - 1);

    update_states_SR(x_hat0, r, B, x_hatNew, EKF_SR_GPS_MEAS_DIM, Bdim);

    // we extract rootPnew (SNew)
    for(size_t i = 0; i < EKF_NUM_ERR_STATES; i++)
    {
        for(size_t j = i; j < EKF_NUM_ERR_STATES; j++)
        {
            SNew[IDX(i, j, EKF_NUM_ERR_STATES)] = B[IDX(i + EKF_SR_GPS_MEAS_DIM, j + EKF_SR_GPS_MEAS_DIM, Bdim)];
        }
    }


    return EKF_OK;
}

static inline EKF_status_enum EKF_SR_update_GPS_P_2D(const float *x_hat0,
													 const float *S0,
													 const float *r,
													 const float *R_GPS_P,
													 float *x_hatNew,
													 float *SNew)
{

    // Stacked matrix B

    enum { BDIM_GPS_P = EKF_SR_GPS_MEAS_DIM_2D + EKF_NUM_ERR_STATES };
    const size_t Bdim = BDIM_GPS_P;
    float B[BDIM_GPS_P*BDIM_GPS_P] = {0};

    float rootR[EKF_SR_GPS_MEAS_DIM_2D * EKF_SR_GPS_MEAS_DIM_2D];
    mat_op_err_enum merr = choleskyUpper(R_GPS_P, rootR, EKF_SR_GPS_MEAS_DIM_2D);
    if(merr != MATH_ERR_OK)
        return EKF_ERR_CHOL_FAILED;

    // forms rootR block
    for(size_t i = 0; i < EKF_SR_GPS_MEAS_DIM_2D; i++)
    {
        for(size_t j = i; j < EKF_SR_GPS_MEAS_DIM_2D; j++)
        {
            B[IDX(i, j, Bdim)] = rootR[IDX(i, j, EKF_SR_GPS_MEAS_DIM_2D)];
        }
    }

    // forms rootP * H'  block
    // H' is [eye; 0] so product is S0(:, 1:3).
    // Because S0 is upper triangular, we just need to paste S0(1:3, 1:3)
    for(size_t i = 0; i < EKF_SR_GPS_MEAS_DIM_2D; i++)
    {
        for(size_t j = i; j < EKF_SR_GPS_MEAS_DIM_2D; j++)
        {
            B[IDX(i + EKF_SR_GPS_MEAS_DIM_2D, j, Bdim)] = S0[IDX(i, j, EKF_NUM_ERR_STATES)];
        }
    }

    // forms rootP block
    // we just paste the upper triangle rootP
    for(size_t i = 0; i < EKF_NUM_ERR_STATES; i++)
    {
        for(size_t j = i; j < EKF_NUM_ERR_STATES; j++)
        {
            B[IDX(i + EKF_SR_GPS_MEAS_DIM_2D, j + EKF_SR_GPS_MEAS_DIM_2D, Bdim)] = S0[IDX(i, j, EKF_NUM_ERR_STATES)];
        }
    }

    // this gives the matrix
    // [rootY rootY*K';
    //    0   rootPnew (SNew)]
    propagate_cov_SR(B, Bdim, Bdim, EKF_SR_GPS_MEAS_DIM_2D, 2*EKF_SR_GPS_MEAS_DIM_2D - 1, 0, EKF_SR_GPS_MEAS_DIM_2D - 1);

    update_states_SR(x_hat0, r, B, x_hatNew, EKF_SR_GPS_MEAS_DIM_2D, Bdim);

    // we extract rootPnew (SNew)
    for(size_t i = 0; i < EKF_NUM_ERR_STATES; i++)
    {
        for(size_t j = i; j < EKF_NUM_ERR_STATES; j++)
        {
            SNew[IDX(i, j, EKF_NUM_ERR_STATES)] = B[IDX(i + EKF_SR_GPS_MEAS_DIM_2D, j + EKF_SR_GPS_MEAS_DIM_2D, Bdim)];
        }
    }


    return EKF_OK;
}


static inline EKF_status_enum EKF_SR_update_GPS_V(const float *x_hat0,
                                                  const float *S0,
                                                  const float *r,
                                                  const float *R_GPS_V,
                                                  float *x_hatNew,
                                                  float *SNew)
{

    // Stacked matrix B
    enum { BDIM_GPS_V = EKF_SR_GPS_MEAS_DIM + EKF_NUM_ERR_STATES };
    const size_t Bdim = BDIM_GPS_V;
    float B[BDIM_GPS_V*BDIM_GPS_V] = {0};

    float rootR[EKF_SR_GPS_MEAS_DIM * EKF_SR_GPS_MEAS_DIM];
    mat_op_err_enum merr = choleskyUpper(R_GPS_V, rootR, EKF_SR_GPS_MEAS_DIM);
    if(merr != MATH_ERR_OK)
        return EKF_ERR_CHOL_FAILED;

    // forms rootR block
    for(size_t i = 0; i < EKF_SR_GPS_MEAS_DIM; i++)
    {
        for(size_t j = i; j < EKF_SR_GPS_MEAS_DIM; j++)
        {
            B[IDX(i, j, Bdim)] = rootR[IDX(i, j, EKF_SR_GPS_MEAS_DIM)];
        }
    }

    // forms rootP * H'  block
    // H' is [0;eye; 0] so product is S0(:, 4:6).
    // Because S0 is upper triangular, we just need to paste S0(1:6, 4:6)
    for(size_t i = 0; i < 2*EKF_SR_GPS_MEAS_DIM; i++)
    {
        for(size_t j = 0; j < EKF_SR_GPS_MEAS_DIM; j++)
        {
            B[IDX(i + EKF_SR_GPS_MEAS_DIM, j, Bdim)] = S0[IDX(i, j + EKF_SR_GPS_MEAS_DIM, EKF_NUM_ERR_STATES)];
        }
    }

    // forms rootP block
    // we just paste the upper triangle rootP
    for(size_t i = 0; i < EKF_NUM_ERR_STATES; i++)
    {
        for(size_t j = i; j < EKF_NUM_ERR_STATES; j++)
        {
            B[IDX(i + EKF_SR_GPS_MEAS_DIM, j + EKF_SR_GPS_MEAS_DIM, Bdim)] = S0[IDX(i, j, EKF_NUM_ERR_STATES)];
        }
    }

    // this gives the matrix
    // [rootY rootY*K'; 
    //    0   rootPnew (SNew)]
    //mat_op_err_enum merr = qr_givens(B, Bdim, Bdim);
    propagate_cov_SR(B, Bdim, Bdim, EKF_SR_GPS_MEAS_DIM, 3*EKF_SR_GPS_MEAS_DIM - 1, 0, EKF_SR_GPS_MEAS_DIM - 1);

    update_states_SR(x_hat0, r, B, x_hatNew, EKF_SR_GPS_MEAS_DIM, Bdim);

    // we extract rootPnew (SNew)
    for(size_t i = 0; i < EKF_NUM_ERR_STATES; i++)
    {
        for(size_t j = i; j < EKF_NUM_ERR_STATES; j++)
        {
            SNew[IDX(i, j, EKF_NUM_ERR_STATES)] = B[IDX(i + EKF_SR_GPS_MEAS_DIM, j + EKF_SR_GPS_MEAS_DIM, Bdim)];
        }
    }


    return EKF_OK;
}

static inline EKF_status_enum EKF_SR_update_GPS_V_2D(const float *x_hat0,
													 const float *S0,
													 const float *r,
													 const float *R_GPS_V,
													 float *x_hatNew,
													 float *SNew)
{

    // Stacked matrix B
    enum { BDIM_GPS_V = EKF_SR_GPS_MEAS_DIM_2D + EKF_NUM_ERR_STATES };
    const size_t Bdim = BDIM_GPS_V;
    float B[BDIM_GPS_V*BDIM_GPS_V] = {0};

    float rootR[EKF_SR_GPS_MEAS_DIM_2D * EKF_SR_GPS_MEAS_DIM_2D];
    mat_op_err_enum merr = choleskyUpper(R_GPS_V, rootR, EKF_SR_GPS_MEAS_DIM_2D);
    if(merr != MATH_ERR_OK)
        return EKF_ERR_CHOL_FAILED;

    // forms rootR block
    for(size_t i = 0; i < EKF_SR_GPS_MEAS_DIM_2D; i++)
    {
        for(size_t j = i; j < EKF_SR_GPS_MEAS_DIM_2D; j++)
        {
            B[IDX(i, j, Bdim)] = rootR[IDX(i, j, EKF_SR_GPS_MEAS_DIM_2D)];
        }
    }

    // forms rootP * H'  block
    // H' is [0;eye; 0] so product is S0(:, 4:6).
    // Because S0 is upper triangular, we just need to paste S0(1:6, 4:6)
    for(size_t i = 0; i < 2*EKF_SR_GPS_MEAS_DIM_2D; i++)
    {
        for(size_t j = 0; j < EKF_SR_GPS_MEAS_DIM_2D; j++)
        {
            B[IDX(i + EKF_SR_GPS_MEAS_DIM_2D, j, Bdim)] = S0[IDX(i, j + EKF_SR_GPS_MEAS_DIM_2D, EKF_NUM_ERR_STATES)];
        }
    }

    // forms rootP block
    // we just paste the upper triangle rootP
    for(size_t i = 0; i < EKF_NUM_ERR_STATES; i++)
    {
        for(size_t j = i; j < EKF_NUM_ERR_STATES; j++)
        {
            B[IDX(i + EKF_SR_GPS_MEAS_DIM_2D, j + EKF_SR_GPS_MEAS_DIM_2D, Bdim)] = S0[IDX(i, j, EKF_NUM_ERR_STATES)];
        }
    }

    // this gives the matrix
    // [rootY rootY*K';
    //    0   rootPnew (SNew)]
    //mat_op_err_enum merr = qr_givens(B, Bdim, Bdim);
    propagate_cov_SR(B, Bdim, Bdim, EKF_SR_GPS_MEAS_DIM_2D, 3*EKF_SR_GPS_MEAS_DIM_2D - 1, 0, EKF_SR_GPS_MEAS_DIM_2D - 1);

    update_states_SR(x_hat0, r, B, x_hatNew, EKF_SR_GPS_MEAS_DIM_2D, Bdim);

    // we extract rootPnew (SNew)
    for(size_t i = 0; i < EKF_NUM_ERR_STATES; i++)
    {
        for(size_t j = i; j < EKF_NUM_ERR_STATES; j++)
        {
            SNew[IDX(i, j, EKF_NUM_ERR_STATES)] = B[IDX(i + EKF_SR_GPS_MEAS_DIM_2D, j + EKF_SR_GPS_MEAS_DIM_2D, Bdim)];
        }
    }


    return EKF_OK;
}


static inline EKF_status_enum EKF_SR_update_mag(const float *x_hat0,
                                                const float *S0,
                                                const float *r,
                                                const EKF_AttitudeCache *AttitudeCache,
                                                const float *rootR_mag,
                                                float *x_hatNew,
                                                float *SNew)
{
    // Stacked matrix B = 
    // [rootR        0;
    //  rootP*H'   rootP]
    enum { BDIM_MAG = EKF_SR_MAG_MEAS_DIM + EKF_NUM_ERR_STATES };
    const size_t Bdim = BDIM_MAG;
    float B[BDIM_MAG*BDIM_MAG] = {0};

    // forms rootR block from precomputed root array
    for(size_t i = 0; i < EKF_SR_MAG_MEAS_DIM; i++)
    {
        B[IDX(i, i, Bdim)] = rootR_mag[i];
    }

    //forms rootP*H_mag' block
    float Hmag[EKF_HMAG_NON_ZERO_ELEMENTS] = {0};
    EKF_get_mag_jacobian(x_hat0, AttitudeCache, Hmag);

    for (size_t j = 0; j < EKF_SR_MAG_MEAS_DIM; j++)
    {
        int aStart = rowPtrHmag[j];
        int aEnd = aStart + rowLenHmag[j];
        for (int a = aStart; a < aEnd; a++)
        {
            int k = Hmag_col[a];
            float Hmag_val = Hmag[a];
            for (size_t i = 0; i <= (size_t)k; i++)
            {
                B[IDX(i + EKF_SR_MAG_MEAS_DIM, j, Bdim)] += S0[IDX(i, k, EKF_NUM_ERR_STATES)] * Hmag_val;
            }
        }
    }


    // forms rootP (S0) block
    for(size_t i = 0; i < EKF_NUM_ERR_STATES; i++)
    {
        for(size_t j = i; j < EKF_NUM_ERR_STATES; j++)
        {
            B[IDX(i + EKF_SR_MAG_MEAS_DIM, j + EKF_SR_MAG_MEAS_DIM, Bdim)] = S0[IDX(i, j, EKF_NUM_ERR_STATES)];
        }
    }

    // this gives the matrix
    // [rootY rootY*K'; 
    //    0   rootPnew (SNew)]
    propagate_cov_SR(B, Bdim, Bdim, EKF_SR_MAG_MEAS_DIM, Bdim-1, 0, EKF_SR_MAG_MEAS_DIM - 1);

    update_states_SR(x_hat0, r, B, x_hatNew, EKF_SR_MAG_MEAS_DIM, Bdim);

    // we extract rootPnew (SNew)
    for(size_t i = 0; i < EKF_NUM_ERR_STATES; i++)
    {
        for(size_t j = i; j < EKF_NUM_ERR_STATES; j++)
        {
            SNew[IDX(i, j, EKF_NUM_ERR_STATES)] = B[IDX(i + EKF_SR_MAG_MEAS_DIM, j + EKF_SR_MAG_MEAS_DIM, Bdim)];
        }
    }

    return EKF_OK;

}


static inline EKF_status_enum EKF_SR_update_baro(const float *x_hat0,
                                                 const float *S0,
                                                 const float *r,
                                                 const float *rootR_baro,
                                                 float *x_hatNew,
                                                 float *SNew)
{

    // Stacked matrix B = 
    // [rootR        0;
    //  rootP*H'   rootP]
    enum { BDIM_BARO = EKF_SR_BARO_MEAS_DIM + EKF_NUM_ERR_STATES };
    const size_t Bdim = BDIM_BARO;
    float B[BDIM_BARO*BDIM_BARO] = {0};

    // forms rootR block from precomputed root array
    for(size_t i = 0; i < EKF_SR_BARO_MEAS_DIM; i++)
    {
        B[IDX(i, i, Bdim)] = rootR_baro[i];
    }

    // forms rootP*H_baro' block;
    // H_baro = [zeros(1,2), h_baro, zeros(1, 15), 1] so matmul follows specific structure and is scheduled
    // we get non-trivial element in H_baro (h_baro)
    float h = -x_hat0[EKF_POS_Z]; // relative height above ground
    float c1 = TEMP_LAPSE/T0;
    float c2 = ACCEL_DUE_GRAV/(GAS_CONST*TEMP_LAPSE);
    float h_baro = PRESS_ASL * c1 * c2 * powf((1.0f - c1*(h+ALT_ASL)), (c2 - 1.0f));

    // first 3 elements in this block are non trivial
    B[IDX(EKF_SR_BARO_MEAS_DIM, 0, Bdim)] = S0[IDX(0, EKF_NUM_ERR_STATES - 1, EKF_NUM_ERR_STATES)] +
                                            S0[IDX(0, 2, EKF_NUM_ERR_STATES)] * h_baro;

    B[IDX(EKF_SR_BARO_MEAS_DIM+1, 0, Bdim)] = S0[IDX(1, EKF_NUM_ERR_STATES - 1, EKF_NUM_ERR_STATES)] +
                                              S0[IDX(1, 2, EKF_NUM_ERR_STATES)] * h_baro;

    B[IDX(EKF_SR_BARO_MEAS_DIM+2, 0, Bdim)] = S0[IDX(2, EKF_NUM_ERR_STATES - 1, EKF_NUM_ERR_STATES)] +
                                              S0[IDX(2, 2, EKF_NUM_ERR_STATES)] * h_baro;

    // rest is assignment
    for (size_t i = EKF_SR_BARO_MEAS_DIM + 3; i < Bdim; i++)
    {
        B[IDX(i, 0, Bdim)] = S0[IDX(i-EKF_SR_BARO_MEAS_DIM, EKF_NUM_ERR_STATES-EKF_SR_BARO_MEAS_DIM, EKF_NUM_ERR_STATES)];
    }

    // forms rootP (S0) block
    for(size_t i = 0; i < EKF_NUM_ERR_STATES; i++)
    {
        for(size_t j = i; j < EKF_NUM_ERR_STATES; j++)
        {
            B[IDX(i + EKF_SR_BARO_MEAS_DIM, j + EKF_SR_BARO_MEAS_DIM, Bdim)] = S0[IDX(i, j, EKF_NUM_ERR_STATES)];
        }
    }


    // this gives the matrix
    // [rootY rootY*K'; 
    //    0   rootPnew (SNew)]
    //mat_op_err_enum merr = qr_givens(B, Bdim, Bdim);
    propagate_cov_SR(B, Bdim, Bdim, EKF_SR_BARO_MEAS_DIM, Bdim-1, 0, 0);

    update_states_SR(x_hat0, r, B, x_hatNew, EKF_SR_BARO_MEAS_DIM, Bdim);

    // we extract rootPnew (SNew)
    for(size_t i = 0; i < EKF_NUM_ERR_STATES; i++)
    {
        for(size_t j = i; j < EKF_NUM_ERR_STATES; j++)
        {
            SNew[IDX(i, j, EKF_NUM_ERR_STATES)] = B[IDX(i + EKF_SR_BARO_MEAS_DIM, j + EKF_SR_BARO_MEAS_DIM, Bdim)];
        }
    }

    return EKF_OK;

}

static inline void EKF_get_model_measurements_SR(const float *x_hat0,
                                                const EKF_measurement_SR *singleMeasurement,
                                                const EKF_AttitudeCache *attitudeTermCache,
                                                float *y_hat)
{
    switch (singleMeasurement->measurementType)
    {
    
        // GPS 3D measurement case
        case EKF_SR_MEAS_GPS_P:
        {
            for(size_t i = 0; i < singleMeasurement->dim; i++)
                y_hat[i] = x_hat0[i + EKF_POS_X];
            
            break;
        }

        case EKF_SR_MEAS_GPS_V:
        {
            for(size_t i = 0; i < singleMeasurement->dim; i++)
                y_hat[i] = x_hat0[i + EKF_VEL_X];
            
            break;
        }

        // GPS 2D measurement case
		case EKF_SR_MEAS_GPS_P_2D:
		{
			for(size_t i = 0; i < singleMeasurement->dim; i++)
				y_hat[i] = x_hat0[i + EKF_POS_X];

			break;
		}

		case EKF_SR_MEAS_GPS_V_2D:
		{
			for(size_t i = 0; i < singleMeasurement->dim; i++)
				y_hat[i] = x_hat0[i + EKF_VEL_X];

			break;
		}

        // mag measures magnetic vector in body frame
        case EKF_SR_MEAS_MAG:
        {
            float magVectNED[3] = {MAG_X, MAG_Y, MAG_Z};

            // DCM parameters for quaternion in x_hat0 which is from body to NED
            float r11 = attitudeTermCache->r11;
            float r12 = attitudeTermCache->r12;
            float r13 = attitudeTermCache->r13;

            float r21 = attitudeTermCache->r21;
            float r22 = attitudeTermCache->r22;
            float r23 = attitudeTermCache->r23;

            float r31 = attitudeTermCache->r31;
            float r32 = attitudeTermCache->r32;
            float r33 = attitudeTermCache->r33;

            // quat is body to NED frame, we transpose immediately to get inverse rotation
            float R_NED2body[9] = {
                r11, r21, r31,
                r12, r22, r32,
                r13, r23, r33
            };
            float magVectBody[3];
            mat_op_err_enum merr;
            merr = mat_mul(R_NED2body, magVectNED, magVectBody, 3, 3, 3, 1);

            float magBias[3] = {x_hat0[EKF_BM_X], x_hat0[EKF_BM_Y], x_hat0[EKF_BM_Z]};
            for(size_t i = 0; i < EKF_MAG_MEAS_DIM; i++)
            {
                y_hat[i] = magVectBody[i] + magBias[i];
            }

            (void)merr;
            break;
        }

        case EKF_SR_MEAS_BARO:
        {
            float h = -x_hat0[EKF_POS_Z];
            y_hat[0] = PRESS_ASL * powf((1.0f - TEMP_LAPSE/T0 * (h + ALT_ASL)), (ACCEL_DUE_GRAV/(GAS_CONST*TEMP_LAPSE)));
            break;
        }

        default:
            return;
            
    }
    return;
}

static inline void update_states_SR(const float *x_hat0,
                                    const float *r,
                                    const float *B,
                                    float *x_hatNew,
                                    const size_t measDim,
                                    const size_t Bdim)
{
    // B has the structure:
    // [rootY rootY*K'; 
    //   0   rootPnew (SNew)]
    // first we solve rootY' * w = r
    // rootY' is lower triangular
    float w[EKF_SR_MAX_MEAS_DIM] = {0};
    for(size_t i = 0; i < measDim; i++)
    {   
        float sum = r[i];
        for(size_t j = 0; j < i; j++)
        {
            sum -= B[IDX(j, i, Bdim)] * w[j];
        }
        w[i] = sum / B[IDX(i, i, Bdim)];
    }

    // then we get the state update by computing K*rootY' * w
    float deltaX[EKF_NUM_ERR_STATES];
    for(size_t i = 0; i < EKF_NUM_ERR_STATES; i++)
    {
        float sum = 0.0f;
        for(size_t j = 0; j < measDim; j++)
        {
            sum += B[IDX(j, i + measDim, Bdim)] * w[j];
        }
        deltaX[i] = sum;
    }

    // update pos and vel
    for(size_t i = EKF_POS_X; i < EKF_VEL_Z + 1; i++)
        x_hatNew[i] = x_hat0[i] + deltaX[i];
    
    
    // update quaternion
    float qOld[4];
    for(size_t i = 0; i < 4; i++)
        qOld[i] = x_hat0[i + EKF_Q_0];
    
    float qInnov[4];
    qInnov[0] = 1.0f;
    for(size_t i = 1; i < 4; i++)
        qInnov[i] = 0.5f * deltaX[i+5];     // err quat (6:8)
    
    float qNew[4];
    mat_op_err_enum merr = quat_mul(qOld, qInnov, qNew);

    (void)merr;

    for(size_t i = 0; i < 4; i++)
        x_hatNew[i + EKF_Q_0] = qNew[i];
    
    
    // update biases
    for(size_t i = EKF_BA_X; i < EKF_NUM_NOM_STATES; i++)
        x_hatNew[i] = x_hat0[i] + deltaX[i-1];  // nominal bias states (10:19), bias error states (9:18)
    
    return;



}

// nz_rows and nz_cols are the row and column indices of the nonzero
static inline void propagate_cov_SR(float *B,
                                    const size_t Brows,
                                    const size_t Bcols,
                                    const size_t nz_row_start,
                                    const size_t nz_row_end,
                                    const size_t nz_col_start,
                                    const size_t nz_col_end)
{
    for (size_t j = nz_col_start; j <= nz_col_end; j++)
    {
        size_t r_pivot = j;
        for (int r_target = (int)nz_row_end; r_target >= (int)nz_row_start; r_target--)
        {
            if ((size_t)r_target <= j) continue;  // skip diagonal and above
            float a = B[IDX(r_pivot,  j, Bcols)];
            float b = B[IDX(r_target, j, Bcols)];
            if (fabsf(b) < 1e-7f * fabsf(a) || (fabsf(a) < 1e-12f && fabsf(b) < 1e-12f))
                continue;
            float r = sqrtf(a*a + b*b);
            float oneOverR = 1.0f / r;
            float c =  a * oneOverR;
            float s = -b * oneOverR;
            for (size_t k = j; k < Bcols; k++)
            {
                float t1 = B[IDX(r_pivot,  k, Bcols)];
                float t2 = B[IDX(r_target, k, Bcols)];
                B[IDX(r_pivot,  k, Bcols)] =  c * t1 - s * t2;
                B[IDX(r_target, k, Bcols)] =  s * t1 + c * t2;
            }
        }
        if (B[IDX(j, j, Bcols)] < 0.0f)
            for (size_t k = j; k < Bcols; k++)
                B[IDX(j, k, Bcols)] = -B[IDX(j, k, Bcols)];
    }
}
