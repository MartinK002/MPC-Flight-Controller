#include "mahoney.h"

static float q[4] = {1, 0, 0, 0};
static float b[3] = {0,0,0};

const float kp = 1.0f;
const float ki = 0.01f;
const float kacc = 1.0f;
const float kmag = 1.0f;


const float mag_hat[3] = {MAG_XM, MAG_YM, MAG_ZM};
const float acc_hat[3] = {0.0f, 0.0f, -1.0f};


static inline void quat_multiply(const float *q1,
								 const float *q2,
								 float *q)
{

    float a1 = q1[0];
    float b1 = q1[1];
    float c1 = q1[2];
    float d1 = q1[3];

    float a2 = q2[0];
    float b2 = q2[1];
    float c2 = q2[2];
    float d2 = q2[3];

    q[0] = a1*a2 - b1*b2 - c1*c2 - d1*d2;
    q[1] = a1*b2 + b1*a2 + c1*d2 - d1*c2;
    q[2] = a1*c2 - b1*d2 + c1*a2 + d1*b2;
    q[3] = a1*d2 + b1*c2 - c1*b2 + d1*a2;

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


void mah_propagate(const float *IMUMeasurements,
				   const float *mag,
				   const bool magAvailable)
{
	// extract incoming accel and gyro measurements (adjusted for nominal bias)
	float acc[3] = {IMUMeasurements[0] - BA_XM, IMUMeasurements[1] - BA_YM, IMUMeasurements[2] - BA_ZM};
	float omega[3] = {IMUMeasurements[3] - BG_XM, IMUMeasurements[4] - BG_YM, IMUMeasurements[5] - BG_ZM};

    // get weighted omega_meas
	float omega_meas[3] = {0};

	// get rotmat of q
	float rotMat[9];
	float qInv[4] = {q[0], -q[1], -q[2], -q[3]};
    quat_to_rotm(qInv, rotMat);

    // fuse accel
	float accNorm = sqrtf(acc[0]*acc[0] + acc[1]*acc[1] + acc[2]*acc[2]);
	float reciprocalAcc;

	if(accNorm > 1e-6)
	{
		reciprocalAcc = 1 / accNorm;

		// normalize measurements
		float normAcc[3];

		normAcc[0] = acc[0] * reciprocalAcc;
		normAcc[1] = acc[1] * reciprocalAcc;
		normAcc[2] = acc[2] * reciprocalAcc;


		// rotate expected grav vector to body frame
	    float gravBody[3] = {0};
	    mat_mul(rotMat, acc_hat, gravBody, 3, 3, 3, 1);




		omega_meas[0] = kacc * (normAcc[1]*gravBody[2] - normAcc[2]*gravBody[1]);

		omega_meas[1] = kacc * (normAcc[2]*gravBody[0] - normAcc[0]*gravBody[2]);

		omega_meas[2] = kacc * (normAcc[0]*gravBody[1] - normAcc[1]*gravBody[0]);

	}



	// fuse mag (if available)
    if(magAvailable)
    {
    	float reciprocalMag;
		float magNorm = sqrtf(mag[0]*mag[0] + mag[1]*mag[1] + mag[2]*mag[2]);

		if(magNorm > 1e-6)
		{
			reciprocalMag = 1 / magNorm;


			float normMag[3];

			float magBody[3] = {0};
			mat_mul(rotMat, mag_hat, magBody, 3, 3, 3 ,1);

			normMag[0] = mag[0] * reciprocalMag;
			normMag[1] = mag[1] * reciprocalMag;
			normMag[2] = mag[2] * reciprocalMag;

			omega_meas[0] += kmag * (normMag[1]*magBody[2] - normMag[2]*magBody[1]);

			omega_meas[1] += kmag * (normMag[2]*magBody[0] - normMag[0]*magBody[2]);

			omega_meas[2] += kmag * (normMag[0]*magBody[1] - normMag[1]*magBody[0]);

		}

    }



    // get p vector in quat form
	float p[4] = {0};

	for(uint8_t i = 0; i < 3; i++)
	{
		p[i+1] = omega[i] - b[i] + kp*omega_meas[i];
	}

	float qdot[4];
	quat_multiply(q, p, qdot);
	qdot[0] *= 0.5f;
	qdot[1] *= 0.5f;
	qdot[2] *= 0.5f;
	qdot[3] *= 0.5f;

	float bdot[3] = {-ki*omega_meas[0], -ki*omega_meas[1], -ki*omega_meas[2]};

	b[0] += bdot[0]*MAH_DT;
	b[1] += bdot[1]*MAH_DT;
	b[2] += bdot[2]*MAH_DT;

	q[0] += qdot[0]*MAH_DT;
	q[1] += qdot[1]*MAH_DT;
	q[2] += qdot[2]*MAH_DT;
	q[3] += qdot[3]*MAH_DT;

	float reciprocalQuat = 1.0f / sqrtf(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3]);
	q[0] *= reciprocalQuat;
	q[1] *= reciprocalQuat;
	q[2] *= reciprocalQuat;
	q[3] *= reciprocalQuat;

}

void mah_set_quat(float *qSet)
{
	q[0] = qSet[0];
	q[1] = qSet[1];
	q[2] = qSet[2];
	q[3] = qSet[3];
}

void mah_get_quat(float *qGet)
{
	qGet[0] = q[0];
	qGet[1] = q[1];
	qGet[2] = q[2];
	qGet[3] = q[3];
}
