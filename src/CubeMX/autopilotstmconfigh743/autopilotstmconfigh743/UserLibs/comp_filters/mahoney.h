#ifndef MAH_H
#define MAH_H

#include <math.h>
#include <stdint.h>
#include <stdbool.h>
#include "matops.h"
#define SIN_IM 0.8876f
#define COS_IM 0.4604f
#define SIN_DM 0.0857f
#define COS_DM 0.9963f

#define MAG_XM (COS_IM*COS_DM)
#define MAG_YM (COS_IM*SIN_DM)
#define MAG_ZM  SIN_IM

#define BA_XM -0.2826f
#define BA_YM  0.3747f
#define BA_ZM -0.3434f

#define BG_XM -0.0002f
#define BG_YM -0.0027f
#define BG_ZM -0.0005f


#define MAH_FREQ 100.0f
#define MAH_DT (1.0f / MAH_FREQ)


void mah_propagate(const float *IMUMeasurements,
				   const float *mag,
				   const bool magAvailable);

void mah_set_quat(float *qSet);
void mah_get_quat(float *qGet);


#endif
