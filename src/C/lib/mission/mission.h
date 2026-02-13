#pragma once

#include "autopilot_suite.h"

typedef struct
{
    const wp_segment *segments;
    size_t numSegments;
}mission_t;

const mission_t *get_mission(void);