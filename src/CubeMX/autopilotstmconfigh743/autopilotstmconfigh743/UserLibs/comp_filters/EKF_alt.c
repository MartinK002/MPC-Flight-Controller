#include "EKF_alt.h"


static float x_hat0[EKF_NUM_STATES] = {0};
static float S0[EKF_NUM_STATES * EKF_NUM_STATES] = {0};

static const float Q12[EKF_NUM_STATES] = {
		1e-1f,
		1e-1f,
		1e-2f,

		1e-2f,
		1e-2f,
		1e-2f,

		1e-4f,
		1e-4f,
		1e-4f,

		1e-1f
};
static const float rootR_baro = 8.6184f;
static const float rootR_baro_alt = 1.0f;

void EKF_set_state_vector(float *xSet)
{
    memcpy(x_hat0, xSet, sizeof(x_hat0));
}

void EKF_get_state_vector(float *xGet)
{
    memcpy(xGet, x_hat0, sizeof(x_hat0));
}

void EKF_set_cov_root(float *SSet)
{
    memcpy(S0, SSet, sizeof(S0));
}

void EKF_get_cov_root(float *SGet)
{
    memcpy(SGet, S0, sizeof(S0));
}


static inline void quat_to_rotm(const float *q,
								float *rotm)
{

    float q1q1, q2q2, q3q3;
    float q0q1, q0q2, q0q3;
    float q1q2, q1q3, q2q3;

    float q0 = q[0];
    float q1 = q[1];
    float q2 = q[2];
    float q3 = q[3];

    q1q1 = 2.0f*q1*q1;
    q2q2 = 2.0f*q2*q2;
    q3q3 = 2.0f*q3*q3;

    q0q1 = 2.0f*q0*q1;
    q0q2 = 2.0f*q0*q2;
    q0q3 = 2.0f*q0*q3;

    q1q2 = 2.0f*q1*q2;
    q1q3 = 2.0f*q1*q3;
    q2q3 = 2.0f*q2*q3;

    rotm[0] = 1.0f - (q2q2 + q3q3);
    rotm[1] = q1q2 - q0q3;
    rotm[2] = q1q3 + q0q2;

    rotm[3] = q1q2 + q0q3;
    rotm[4] = 1.0f - (q1q1 + q3q3);
    rotm[5] = q2q3 - q0q1;

    rotm[6] = q1q3 - q0q2;
    rotm[7] = q2q3 + q0q1;
    rotm[8] = 1.0f - (q1q1 + q2q2);

}

static inline void EKF_posterior_update_states_nav(const float *r,
												   const float *B,
												   const size_t measDim,
												   const size_t Bdim)
{
    // B has the structure:
    // [rootY rootY*K';
    //   0   rootPnew (SNew)]
    // first we solve rootY' * w = r
    // rootY' is lower triangular
    float w[EKF_SR_MAX_MEAS_DIM] = {0};
    float x_hatNew[EKF_NUM_STATES] = {0};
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
    float deltaX[EKF_NUM_STATES];
    for(size_t i = 0; i < EKF_NUM_STATES; i++)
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


    // update biases
    for(size_t i = EKF_BA_X; i < EKF_NUM_STATES; i++)
        x_hatNew[i] = x_hat0[i] + deltaX[i];

    memcpy(x_hat0, x_hatNew, sizeof(x_hatNew));



}

static inline void EKF_prior_update_states_nav(const float *IMUMeasurements,
											   const float *rotm)
{
	float dt = EKF_DISC_PERIOD_NAV;
	// rotate corrected accel measurement into NED frame
	float vdot[3];
	float accel[3] = {IMUMeasurements[0] - x_hat0[6], IMUMeasurements[1] - x_hat0[7], IMUMeasurements[2] - x_hat0[8]};
	float accelNED[3];

	mat_mul(rotm, accel, accelNED, 3, 3, 3, 1);

	// integrate velocity and pos dynamics
	vdot[0] = accelNED[0];
	vdot[1] = accelNED[1];
	vdot[2] = accelNED[2] + ACCEL_GRAV;

	x_hat0[0] += x_hat0[3] * dt;
	x_hat0[1] += x_hat0[4] * dt;
	x_hat0[2] += x_hat0[5] * dt;

	x_hat0[3] += vdot[0] * dt;
	x_hat0[4] += vdot[1] * dt;
	x_hat0[5] += vdot[2] * dt;
}


static inline void propagate_cov_SR(float * restrict B,
                                    const size_t Brows,
                                    const size_t Bcols,
                                    const size_t nz_row_start,
                                    const size_t nz_row_end,
                                    const size_t nz_col_start,
                                    const size_t nz_col_end)
{
    (void)Brows;

    for (size_t j = nz_col_start; j <= nz_col_end; j++)
    {
        float * restrict row_pivot = B + j * Bcols;

        for (int r_target = (int)nz_row_end; r_target >= (int)nz_row_start; r_target--)
        {
            if ((size_t)r_target <= j) continue;

            float * restrict row_target = B + r_target * Bcols;

            float a = row_pivot[j];
            float b = row_target[j];

            if (fabsf(b) < 1e-7f * fabsf(a) || (fabsf(a) < 1e-12f && fabsf(b) < 1e-12f))
                continue;

            float oneOverR = 1.0f / sqrtf(a*a + b*b);
            float c =  a * oneOverR;
            float s = -b * oneOverR;

            float * restrict pu = row_pivot  + j;
            float * restrict pl = row_target + j;
            size_t len = Bcols - j;

            for (size_t k = 0; k < len; k++)
            {
                float t1 = pu[k];
                float t2 = pl[k];
                pu[k] =  c * t1 - s * t2;
                pl[k] =  s * t1 + c * t2;
            }
        }

        if (row_pivot[j] < 0.0f)
        {
            float * restrict row_diag = row_pivot + j;
            size_t len = Bcols - j;
            for (size_t k = 0; k < len; k++)
                row_diag[k] = -row_diag[k];
        }
    }
}

static inline void EKF_prior_update_covariance(const float *IMUMeasurements,
											   const float *rotm)
{
	float dt = EKF_DISC_PERIOD_NAV;

	float priorStackedMatrix[2*EKF_NUM_STATES * EKF_NUM_STATES] = {0};

	// constructing transpose of system jacobian
	float jacobianTranspose[EKF_NUM_STATES*EKF_NUM_STATES] = {0};

	// eye diagonal
	for(size_t r = 0; r < EKF_NUM_STATES; r++)
		jacobianTranspose[IDX(r,r,EKF_NUM_STATES)] = 1.0f;

	// eye*dt block (pos velocity coupling)
	jacobianTranspose[IDX(3,0,EKF_NUM_STATES)] = dt;
	jacobianTranspose[IDX(4,1,EKF_NUM_STATES)] = dt;
	jacobianTranspose[IDX(5,2,EKF_NUM_STATES)] = dt;

	// -rotm'*dt block
	for(size_t r = 0; r < 3; r++)
	{
		for(size_t c = 0; c < 3; c++)
		{
			jacobianTranspose[IDX(6+r,3+c, EKF_NUM_STATES)] = rotm[IDX(c,r,3)] * -dt;
		}
	}

	// computes S0*F'
	for (size_t i = 0; i < EKF_NUM_STATES; i++)
	{
	    for (size_t j = 0; j < EKF_NUM_STATES; j++)
	    {
	        float sum = 0.0f;
	        size_t kmin = (i > j) ? i : j;          // k >= max(i,j)
	        for (size_t k = kmin; k < EKF_NUM_STATES; k++)
	            sum += S0[IDX(i,k,EKF_NUM_STATES)] * jacobianTranspose[IDX(k,j,EKF_NUM_STATES)];
	        priorStackedMatrix[IDX(i,j,EKF_NUM_STATES)] = sum;
	    }
	}

	for(size_t i = 0; i < EKF_NUM_STATES; i++)
	{
		priorStackedMatrix[IDX(i+EKF_NUM_STATES, i, EKF_NUM_STATES)] = Q12[i];
	}


	propagate_cov_SR(priorStackedMatrix,
			         2*EKF_NUM_STATES,
					 EKF_NUM_STATES,
					 0,
					 2*EKF_NUM_STATES - 1,
					 0,
					 EKF_NUM_STATES - 1);


	for(size_t r = 0; r < EKF_NUM_STATES; r++)
	{
		for(size_t c = 0; c < EKF_NUM_STATES; c++)
		{
			S0[IDX(r,c,EKF_NUM_STATES)] = priorStackedMatrix[IDX(r,c,EKF_NUM_STATES)];
		}
	}



}

// ALTERNATE POS ONLY EKF
EKF_status_enum_nav EKF_propagateSR_nav(const float *IMUMeasurements,
									    const float *quat)
{
	float rotm[9];
	quat_to_rotm(quat, rotm);

	EKF_prior_update_states_nav(IMUMeasurements, rotm);

	EKF_prior_update_covariance(IMUMeasurements, rotm);

	return EKF_NAV_OK;

}

EKF_status_enum_nav EKF_update_GPS_SR(const EKF_measurement_SR_nav *singleMeasurement)
{

	// get residual
	float r[EKF_SR_GPS_MEAS_DIM];
	for(size_t i = 0; i < EKF_SR_GPS_MEAS_DIM; i++)
	{
		r[i] = singleMeasurement->y[i] - x_hat0[i];
	}

	// form posterior stacked matrix
	const uint8_t Bdim = EKF_NUM_STATES + EKF_SR_GPS_MEAS_DIM;
	float posteriorStackedMatrix[(EKF_NUM_STATES + EKF_SR_GPS_MEAS_DIM) * (EKF_NUM_STATES + EKF_SR_GPS_MEAS_DIM)] = {0};

	float rootR[EKF_SR_GPS_MEAS_DIM*EKF_SR_GPS_MEAS_DIM] = {0};
	mat_op_err_enum merr = choleskyUpper(singleMeasurement->R, rootR, EKF_SR_GPS_MEAS_DIM);
	if(merr != MATH_ERR_OK)
	        return EKF_NAV_ERR_CHOL_FAILED;


	// forms rootR block
	for(size_t i = 0; i < EKF_SR_GPS_MEAS_DIM; i++)
	{
	  for(size_t j = i; j < EKF_SR_GPS_MEAS_DIM; j++)
	  {
	    posteriorStackedMatrix[IDX(i, j, Bdim)] = rootR[IDX(i, j, EKF_SR_GPS_MEAS_DIM)];
	  }
	}

	// forms rootP * H'  block
	// H' is [eye; 0] so product is S0(:, 1:6).
	// Because S0 is upper triangular, we just need to paste S0(1:6, 1:6)
	for(size_t i = 0; i < EKF_SR_GPS_MEAS_DIM; i++)
	{
		for(size_t j = i; j < EKF_SR_GPS_MEAS_DIM; j++)
		{
			posteriorStackedMatrix[IDX(i + EKF_SR_GPS_MEAS_DIM, j, Bdim)] = S0[IDX(i, j, EKF_NUM_STATES)];
		}
	}

	// forms rootP block
	// we just paste the upper triangle rootP
	for(size_t i = 0; i < EKF_NUM_STATES; i++)
	{
		for(size_t j = i; j < EKF_NUM_STATES; j++)
		{
			posteriorStackedMatrix[IDX(i + EKF_SR_GPS_MEAS_DIM, j + EKF_SR_GPS_MEAS_DIM, Bdim)] = S0[IDX(i, j, EKF_NUM_STATES)];
		}
	}


	propagate_cov_SR(posteriorStackedMatrix,
					 Bdim,
					 Bdim,
					 EKF_SR_GPS_MEAS_DIM,
					 2*EKF_SR_GPS_MEAS_DIM - 1,
					 0,
					 EKF_SR_GPS_MEAS_DIM-1);

	EKF_posterior_update_states_nav(r,
									posteriorStackedMatrix,
									EKF_SR_GPS_MEAS_DIM,
									Bdim);


    for(size_t r = 0; r < EKF_NUM_STATES; r++)
	{
		for(size_t c = 0; c < EKF_NUM_STATES; c++)
		{
			S0[IDX(r,c,EKF_NUM_STATES)] = posteriorStackedMatrix[IDX(r+EKF_SR_GPS_MEAS_DIM,c+EKF_SR_GPS_MEAS_DIM,Bdim)];
		}
	}

	return EKF_NAV_OK;

}


EKF_status_enum_nav EKF_update_baro_SR(const EKF_measurement_SR_nav *singleMeasurement)
{

	// get residual
	float r[EKF_SR_MAX_MEAS_DIM] = {0};
	float h = -x_hat0[EKF_POS_Z];
	float c1 = TEMP_LAPSE/T0;
	float c2 = ACCEL_DUE_GRAV/(GAS_CONST*TEMP_LAPSE);
	float y_hat = PRESS_ASL * powf((1.0f - c1 * (h)), c2);

	r[0] = singleMeasurement->y[0] - y_hat;


	// forms rootR block from precomputed root array
	const uint8_t Bdim = EKF_NUM_STATES + EKF_SR_BARO_MEAS_DIM;
	float posteriorStackedMatrix[(EKF_NUM_STATES + EKF_SR_BARO_MEAS_DIM) * (EKF_NUM_STATES + EKF_SR_BARO_MEAS_DIM)] = {0};
	posteriorStackedMatrix[0] = rootR_baro;

	// forms rootP*H_baro' block;
	// we get non-trivial element in H_baro (h_baro)
	float h_baro = PRESS_ASL * c1 * c2 * powf((1.0f - c1*(h)), (c2 - 1.0f));

	// first 3 elements in this block are non trivial
	posteriorStackedMatrix[IDX(EKF_SR_BARO_MEAS_DIM, 0, Bdim)] = S0[IDX(0, EKF_NUM_STATES - 1, EKF_NUM_STATES)] +
											                     S0[IDX(0, 2, EKF_NUM_STATES)] * h_baro;

	posteriorStackedMatrix[IDX(EKF_SR_BARO_MEAS_DIM+1, 0, Bdim)] = S0[IDX(1, EKF_NUM_STATES - 1, EKF_NUM_STATES)] +
											  	  	  	  	  	   S0[IDX(1, 2, EKF_NUM_STATES)] * h_baro;

	posteriorStackedMatrix[IDX(EKF_SR_BARO_MEAS_DIM+2, 0, Bdim)] = S0[IDX(2, EKF_NUM_STATES - 1, EKF_NUM_STATES)] +
											  	  	  	  	  	   S0[IDX(2, 2, EKF_NUM_STATES)] * h_baro;

	// rest is assignment
	for (size_t i = EKF_SR_BARO_MEAS_DIM + 3; i < Bdim; i++)
	{
		posteriorStackedMatrix[IDX(i, 0, Bdim)] = S0[IDX(i-EKF_SR_BARO_MEAS_DIM, EKF_NUM_STATES-EKF_SR_BARO_MEAS_DIM, EKF_NUM_STATES)];
	}

	// forms rootP (S0) block
	for(size_t i = 0; i < EKF_NUM_STATES; i++)
	{
		for(size_t j = i; j < EKF_NUM_STATES; j++)
		{
			posteriorStackedMatrix[IDX(i + EKF_SR_BARO_MEAS_DIM, j + EKF_SR_BARO_MEAS_DIM, Bdim)] = S0[IDX(i, j, EKF_NUM_STATES)];
		}
	}

	propagate_cov_SR(posteriorStackedMatrix,
					 Bdim,
					 Bdim,
					 EKF_SR_BARO_MEAS_DIM,
					 Bdim-1,
					 0,
					 0);

	EKF_posterior_update_states_nav(r,
									posteriorStackedMatrix,
									EKF_SR_BARO_MEAS_DIM,
									Bdim);

	return EKF_NAV_OK;

}


EKF_status_enum_nav EKF_update_baro_alt_SR(const EKF_measurement_SR_nav *singleMeasurement)
{

	// get residual
	float r[EKF_SR_MAX_MEAS_DIM] = {0};
	float y_hat = x_hat0[2] + x_hat0[9];
	//float c1 = TEMP_LAPSE/T0;
	float oneOverc1 = T0/TEMP_LAPSE;
	//float c2 = ACCEL_DUE_GRAV/(GAS_CONST*TEMP_LAPSE);
	float oneOverc2 = (GAS_CONST*TEMP_LAPSE)/ACCEL_DUE_GRAV;
	//float y_hat = PRESS_ASL * powf((1.0f - c1 * (h)), c2);
	float measPress = singleMeasurement->y[0];
	float y = (powf((measPress/PRESS_ASL), oneOverc2) - 1.0f) * oneOverc1;

	r[0] = y - y_hat;


	// forms rootR block from precomputed root array
	const uint8_t Bdim = EKF_NUM_STATES + EKF_SR_BARO_MEAS_DIM;
	float posteriorStackedMatrix[(EKF_NUM_STATES + EKF_SR_BARO_MEAS_DIM) * (EKF_NUM_STATES + EKF_SR_BARO_MEAS_DIM)] = {0};
	posteriorStackedMatrix[0] = rootR_baro_alt;

	// forms rootP*H_baro' block;
	// H_baro = [0 0 1 0 0 0 0 0 0 1] so S0*H_baro' is i-th rown 2nd col + i-th row 9th col
	// elements summed for every row.
	for(size_t i = 0; i < EKF_NUM_STATES; i++)
	{
		posteriorStackedMatrix[IDX(i+EKF_SR_BARO_MEAS_DIM,0, Bdim)] =
		S0[IDX(i, 2, EKF_NUM_STATES)] + S0[IDX(i, 9, EKF_NUM_STATES)];
	}

	// rest is assignment
	for (size_t i = EKF_SR_BARO_MEAS_DIM + 3; i < Bdim; i++)
	{
		posteriorStackedMatrix[IDX(i, 0, Bdim)] = S0[IDX(i-EKF_SR_BARO_MEAS_DIM, EKF_NUM_STATES-EKF_SR_BARO_MEAS_DIM, EKF_NUM_STATES)];
	}

	// forms rootP (S0) block
	for(size_t i = 0; i < EKF_NUM_STATES; i++)
	{
		for(size_t j = i; j < EKF_NUM_STATES; j++)
		{
			posteriorStackedMatrix[IDX(i + EKF_SR_BARO_MEAS_DIM, j + EKF_SR_BARO_MEAS_DIM, Bdim)] = S0[IDX(i, j, EKF_NUM_STATES)];
		}
	}


	propagate_cov_SR(posteriorStackedMatrix,
					 Bdim,
					 Bdim,
					 EKF_SR_BARO_MEAS_DIM,
					 Bdim-1,
					 0,
					 0);


	EKF_posterior_update_states_nav(r,
									posteriorStackedMatrix,
									EKF_SR_BARO_MEAS_DIM,
									Bdim);

	for(size_t i = 0; i < EKF_NUM_STATES; i++)
	{
		for(size_t j = 0; j < EKF_NUM_STATES; j++)
		{
			S0[IDX(i,j, EKF_NUM_STATES)] = posteriorStackedMatrix[IDX(i+EKF_SR_BARO_MEAS_DIM, j+EKF_SR_BARO_MEAS_DIM, Bdim)];
		}
	}

	return EKF_NAV_OK;

}
