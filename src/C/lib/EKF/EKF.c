#include "EKF.h"
#include "matops.h"




// column index of element in value array Fn
const uint8_t colIdxFn[EKF_FN_NON_ZERO_ELEMENTS] = 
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
const uint8_t colIdxFb[EKF_FB_NON_ZERO_ELEMENTS] = 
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

EKF_status_enum EKF_propagate(const float *x_hat0, 
                              const float *P0, 
                              const float *IMUMeasurements, 
                              float *x_hatNew, 
                              float *PNew)
{
    EKF_status_enum ekferr;


    float Fn[EKF_FN_NON_ZERO_ELEMENTS];
    float Fb[EKF_FB_NON_ZERO_ELEMENTS];
    EKF_get_sys_jacobian(x_hat0, IMUMeasurements, Fn, Fb);

    float PNew[EKF_NUM_ERR_STATES*EKF_NUM_ERR_STATES] = {0};


    /* Covariance propagation F*P*F' + Q */
    // FnPnFn' + FnPnbFb' + (FnPnbFb')' + FbPbFb' + Qnn = Pnn
    // Allocating all partitions of P0
    float Pnn[PNN_NUM_ROWS*PNN_NUM_COLS];
    for (size_t i = 0; i < PNN_NUM_ROWS; i++)
    {
        for(size_t j = 0; j < PNN_NUM_COLS; j++)
            Pnn[IDX(i,j,PNN_NUM_COLS)] = P0[IDX(i,j,P_NUM_COLS)];
    }

    float Pnb[PNB_NUM_ROWS*PNB_NUM_COLS];
    for (size_t i = 0; i < PNB_NUM_ROWS; i++)
    {
        for(size_t j = 0; j < PNB_NUM_COLS; j++)
            Pnb[IDX(i,j,PNB_NUM_COLS)] = P0[IDX(i,j+PNN_NUM_COLS,P_NUM_COLS)];
    }

    float Pbb[PBB_NUM_ROWS*PBB_NUM_COLS];
    for (size_t i = 0; i < PBB_NUM_ROWS; i++)
    {
        for(size_t j = 0; j < PBB_NUM_COLS; j++)
            Pbb[IDX(i,j,PNB_NUM_COLS)] = P0[IDX(i+PNN_NUM_ROWS,j+PNN_NUM_COLS,P_NUM_COLS)];
    }


    float PnnNew[PNN_NUM_ROWS*PNN_NUM_COLS];
    // Pnn = ...
    // + FnPnnFn'
    for (size_t i = 0; i < PNN_NUM_ROWS; i++)
    {
        for (size_t j = i; j < PNN_NUM_COLS; j++)
        {
            float sum = 0.0f;

            for (int a = rowPtrFn[i]; a < rowPtrFn[i] + rowLenFn[i]; a++)
            {
                int k = Fn_col[a];
                float Fik = Fn[a];

                for (int b = rowPtrFn[j]; b < rowPtrFn[j] + rowLenFn[j]; b++)
                {
                    int l = Fn_col[b];
                    float Fjl = Fn[b];

                    sum += Fik * Pnn[IDX(k,l,PNN_NUM_COLS)] * Fjl;
                }
            }

            PnnNew[IDX(i,j,PNN_NUM_COLS)] = sum;
            PnnNew[IDX(j,i,PNN_NUM_COLS)] = sum;  // symmetry
        }
    }

    // + FnPnbFb'
    float PnbNew[PNB_NUM_ROWS*PNB_NUM_COLS] = {0};
    for (size_t i = 0; i < PNN_NUM_ROWS; i++)
    {
        for (size_t j = 0; j < PNN_NUM_COLS; j++)
        {
            float sum = 0.0f;

            for (int a = rowPtrFn[i]; a < rowPtrFn[i] + rowLenFn[i]; a++)
            {
                int k = Fn_col[a];
                float Fik = Fn[a];

                for (int b = rowPtrFb[j]; b < rowPtrFb[j] + rowLenFb[j]; b++)
                {
                    int l = Fb_col[b];
                    float Fjl = Fb[b];

                    sum += Fik * Pnb[IDX(k,l,PNB_NUM_COLS)] * Fjl;
                }
            }

            PnnNew[IDX(i,j,PNB_NUM_COLS)] += sum;
        }
    }

    // + FbPbnFn' which is (FnPnbFb')'
    for (size_t i = 0; i < PNN_NUM_ROWS; i++)
    {
        for (size_t j = 0; j < PNN_NUM_COLS; j++)
        {
            PnnNew[IDX(i,j,PNN_NUM_COLS)] += PnnNew[IDX(j,i,PNN_NUM_COLS)];
        }
    }

    // + FbPbbFb'
    for (size_t i = 0; i < PNN_NUM_ROWS; i++)
    {
        for (size_t j = i; j < PNN_NUM_COLS; j++)
        {
            float sum = 0.0f;

            for (int a = rowPtrFb[i]; a < rowPtrFb[i] + rowLenFb[i]; a++)
            {
                int k = Fb_col[a];
                float Fik = Fb[a];

                for (int b = rowPtrFb[j]; b < rowPtrFb[j] + rowLenFb[j]; b++)
                {
                    int l = Fb_col[b];
                    float Fjl = Fb[b];

                    sum += Fik * Pbb[IDX(k,l,PBB_NUM_COLS)] * Fjl;
                }
            }

            PnnNew[IDX(i,j,PNN_NUM_COLS)] += sum;
            PnnNew[IDX(j,i,PNN_NUM_COLS)] += sum;  // symmetry
        }
    }

    // Pnb = ...
    // + FnPnb
    float PnbNew[PNB_NUM_ROWS*PNB_NUM_COLS] = {0};
    for (size_t i = 0; i < PNB_NUM_ROWS; i++)
    {
        
        for (int a = rowPtrFn[i]; a < rowPtrFn[i] + rowLenFn[i]; a++)
        {
            int k = Fn_col[a];
            float Fik = Fn[a];

            for (size_t j = 0; j < PNB_NUM_COLS; j++)
            {
                PnbNew[IDX(i,j,PNB_NUM_COLS)] += Fik * Pnb[IDX(k, j, PNB_NUM_COLS)];
            }
        }
    }

    // + FbPb
    for (size_t i = 0; i < PNB_NUM_ROWS; i++)
    {
        
        for (int a = rowPtrFb[i]; a < rowPtrFb[i] + rowLenFb[i]; a++)
        {
            int k = Fb_col[a];
            float Fik = Fb[a];

            for (size_t j = 0; j < PNB_NUM_COLS; j++)
            {
                PnbNew[IDX(i,j,PNB_NUM_COLS)] += Fik * Pbb[IDX(k, j, PBB_NUM_COLS)];
            }
        }
    }

    // Packing to PNew
    // Pnn
    for (size_t i = 0; i < PNN_NUM_ROWS; i++)
    {
        for(size_t j = 0; j < PNN_NUM_COLS; j++)
            PNew[IDX(i,j,P_NUM_COLS)] = PnnNew[IDX(i,j,PNN_NUM_COLS)];
    }

    //Pnb and Pbn
    for (size_t i = 0; i < PNB_NUM_ROWS; i++)
    {
        for(size_t j = 0; j < PNB_NUM_COLS; j++)
        {
            PNew[IDX(i, j+PNN_NUM_COLS, P_NUM_COLS)] = Pnb[IDX(i, j, PNB_NUM_COLS)];
            PNew[IDX(j + PNN_NUM_COLS, i, P_NUM_COLS)] = Pnb[IDX(i, j, PNB_NUM_COLS)];
        }
    }
    
    // Pbb stays the same

    /* Process noise covariance increment */
    // tba


    

}

inline void EKF_get_sys_jacobian(const float *x_hat0,
                                 const float *IMUMeasurements,
                                 float *Fn,
                                 float *Fb)
{

    // NOTE: this function outputs the values of the system jacobian
    //       The jacobian is partitioned as explained below.
    //
    // The partition used is as follows:
    //
    // F(9x9)       |     Fb(9x10)
    //--------------+--------------
    // 0(10x9)      |     I(10x10)
    //
    // Only Fn and Fb are returned in row array form contatining non-zero elements

    /* Precomputing commonly used terms*/
    const float dt = EKF_DISC_PERIOD;

    // bias corrected accelerometer measurements on x y and z axes
    float fc1 = (IMUMeasurements[0] - x_hat0[10]);
    float fc2 = (IMUMeasurements[1] - x_hat0[11]);
    float fc3 = (IMUMeasurements[2] - x_hat0[12]);

    // quat at indexes q0 -> 6 q1 -> 7 q2 -> 8 q3 -> 9
    float q0 = x_hat0[6];
    float q1 = x_hat0[7];
    float q2 = x_hat0[8];
    float q3 = x_hat0[9];

    float q1q1 = 2.0f*q1*q1;
    float q2q2 = 2.0f*q2*q2;
    float q3q3 = 2.0f*q3*q3;

    float q0q1 = 2.0f*q1*q0;
    float q0q2 = 2.0f*q2*q0;
    float q0q3 = 2.0f*q3*q0;

    float q1q2 = 2.0f*q1*q2;
    float q1q3 = 2.0f*q1*q3;
    float q2q3 = 2.0f*q2*q3;

    float r11 = (1.0f - (q2q2 + q3q3))*dt;
    float r12 = ((q1q2 - q0q3))*dt;
    float r13 = ((q1q3 + q0q2))*dt;
    float r22 = (1.0f - (q1q1 + q3q3))*dt;
    float r23 = ((q2q3 - q0q1))*dt;
    float r33 = (1.0f - (q1q1 + q2q2))*dt;

    // bias corrected gyroscope readings (pre-scaling by deltaT to save compute)
    float omegac1 = (IMUMeasurements[3] - x_hat0[13])*dt;
    float omegac2 = (IMUMeasurements[4] - x_hat0[14])*dt;
    float omegac3 = (IMUMeasurements[5] - x_hat0[15])*dt;

    float fc2r13 = fc2*r13;
    float fc3r12 = fc3*r12;
    float fc1r23 = fc1*r23;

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
        (fc2*r13 - fc3*r12),
        1.0f,
        (fc2*r23 - fc3*r22),
        1.0f,
        -(fc3*r23 - fc2*r33),
        1.0f,
        1.0f,
        -omegac3,
        omegac2 + 1.0f
    };
    memcpy(Fn, FnBuff, sizeof(FnBuff));

    // non-zero elements of Fb in row array
    float FbBuff[EKF_FB_NON_ZERO_ELEMENTS] = 
    {
        -(fc1*r13 - fc3*r11),
        (fc1*r12 - fc2*r11),
        -r11,
        -r12,
        -r13,
        (fc3*r12 - fc1*r23),
        -(fc2*r12 - fc1*r22),
        -r12,
        -r22,
        -r23,
        (fc3*r13 - fc1*r33),
        -(fc2*r13 - fc1*r23),
        -r13,
        -r23,
        -r33,
        omegac3,
        -omegac2,
        -dt,
        omegac1,
        -dt,
        -omegac1,
        -dt,
    };
    memcpy(Fb, FbBuff, sizeof(FbBuff));

    return;
}