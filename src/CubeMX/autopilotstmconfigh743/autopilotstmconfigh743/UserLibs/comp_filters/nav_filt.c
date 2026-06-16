#include "nav_filt.h"


const float kp_pos = 2.0f;
const float kp_vel = 0.05f;
const float ki_ba = 0.0f;

static float pos[3] = {0};
static float vel[3] = {0};
static float ba[3] = {BA_XN, BA_YN, BA_ZN};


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


void nav_filt(const float *IMUMeasurements,
			  const float *gpsPos,
			  const float *gpsVel,
			  const float *quat,
			  const bool gpsAvailable)
{
	// get rotmat of quat (quat is body to NED)
	float rotm[9];
	quat_to_rotm(quat, rotm);

	// rotate corrected accel measurement into NED frame
	float vdot[3];
	float accel[3] = {IMUMeasurements[0] - ba[0], IMUMeasurements[1] - ba[1], IMUMeasurements[2] - ba[2]};
	float accelNED[3];

	mat_mul(rotm, accel, accelNED, 3, 3, 3, 1);

	// integrate velocity and pos dynamics
	vdot[0] = accelNED[0];
	vdot[1] = accelNED[1];
	vdot[2] = accelNED[2] + ACCEL_GRAV;

	pos[0] += vel[0] * NAV_FILT_DT;
	pos[1] += vel[1] * NAV_FILT_DT;
	pos[2] += vel[2] * NAV_FILT_DT;

	vel[0] += vdot[0] * NAV_FILT_DT;
	vel[1] += vdot[1] * NAV_FILT_DT;
	vel[2] += vdot[2] * NAV_FILT_DT;


	// correct pos and vel with gps measurements if they are available
	if(gpsAvailable)
	{
		float posError[3] = {gpsPos[0] - pos[0],
							 gpsPos[1] - pos[1],
							 gpsPos[2] - pos[2]};

		float velError[3] = {gpsVel[0] - vel[0],
						     gpsVel[1] - vel[1],
				             gpsVel[2] - vel[2]};

		pos[0] += posError[0] * kp_pos;
		pos[1] += posError[1] * kp_pos;
		pos[2] += posError[2] * kp_pos;

		vel[0] += velError[0] * kp_vel;
		vel[1] += velError[1] * kp_vel;
		vel[2] += velError[2] * kp_vel;

		ba[0] += velError[0] * ki_ba;
		ba[1] += velError[1] * ki_ba;
		ba[2] += velError[2] * ki_ba;

	}


}


void nav_filt_get_pos_vel(float *posGet,
						  float *velGet)
{
	posGet[0] = pos[0];
	posGet[1] = pos[1];
	posGet[2] = pos[2];

	velGet[0] = vel[0];
	velGet[1] = vel[1];
	velGet[2] = vel[2];
}

void nav_filt_set_pos_vel(float *posSet,
		  	  	  	  	  float *velSet)
{
	pos[0] = posSet[0];
	pos[1] = posSet[1];
	pos[2] = posSet[2];

	vel[0] = velSet[0];
	vel[1] = velSet[1];
	vel[2] = velSet[2];
}

