#ifndef NAV_FILT_H
#define NAV_FILT_H

#include <math.h>
#include <stdint.h>
#include <stdbool.h>
#include "matops.h"
#include "global_constants.h"

#define NAV_FILT_FREQ 100.0f
#define NAV_FILT_DT (1.0f/NAV_FILT_FREQ)

#define BA_XN -0.2826f
#define BA_YN  0.3747f
#define BA_ZN -0.3434f

void nav_filt(const float *IMUMeasurements,
			  const float *gpsPos,
			  const float *gpsVel,
			  const float *quat,
			  const bool gpsAvailable);


void nav_filt_get_pos_vel(float *pos,
						  float *vel);
void nav_filt_set_pos_vel(float *pos,
		  	  	  	  	  float *vel);

#endif
