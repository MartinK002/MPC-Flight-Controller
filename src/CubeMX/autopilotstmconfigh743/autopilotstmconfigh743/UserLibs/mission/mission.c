#include "mission.h"

static const wp_segment missionSegments[] = 
{

// Segment number: 1
{
.startPoint = {10.0f, 0.0f},
.startAlt = -10.0f,
.endPoint = {125.0f, 0.0f},
.endAlt = -15.0f,
.threshold = 10.0f,
.centerPoint = {0.0f, 0.0f},
.loitDir = 0,
.desiredVel = 10.0f,
.radius = 1e6f,
.numTurns = 0.0f,
.mode = L1_LINE,
},

// Segment number: 2
{
.startPoint = {125.0f, 0.0f},
.startAlt = -15.0f,
.endPoint = {175.0f, -0.0f},
.endAlt = -15.0f,
.threshold = 10.0f,
.centerPoint = {150.0f, 0.0f},
.loitDir = -1,
.desiredVel = 10.0f,
.radius = 25.0f,
.numTurns = 1.5f,
.mode = L1_LOITER,
},

// Segment number: 3
{
.startPoint = {150.0f, 0.0f},
.startAlt = -15.0f,
.endPoint = {105.046257f, -89.907486f},
.endAlt = -10.5046253f,
.threshold = 10.0f,
.centerPoint = {0.0f, 0.0f},
.loitDir = 0,
.desiredVel = 9.0f,
.radius = 1e6f,
.numTurns = 0.0f,
.mode = L1_LINE,
},

// Segment number: 4
{
.startPoint = {105.046257f, -89.907486f},
.startAlt = -10.5046253f,
.endPoint = {88.7162247f, -100.0f},
.endAlt = -9.37312412f,
.threshold = 10.0f,
.centerPoint = {88.7162247f, -81.7424774f},
.loitDir = -1,
.desiredVel = 9.0f,
.radius = 18.2575264f,
.numTurns = 0.0f,
.mode = L1_ARC_TRANSITION,
},

// Segment number: 5
{
.startPoint = {88.7162247f, -100.0f},
.startAlt = -9.37312412f,
.endPoint = {35.0f, -100.0f},
.endAlt = -5.0f,
.threshold = 10.0f,
.centerPoint = {0.0f, 0.0f},
.loitDir = 0,
.desiredVel = 9.0f,
.radius = 1e6f,
.numTurns = 0.0f,
.mode = L1_LINE,
},

// Segment number: 6
{
.startPoint = {35.0f, -100.0f},
.startAlt = -5.0f,
.endPoint = {35.0f, -100.0f},
.endAlt = -5.0f,
.threshold = 10.0f,
.centerPoint = {10.0f, -100.0f},
.loitDir = 1,
.desiredVel = 9.0f,
.radius = 25.0f,
.numTurns = 1.0f,
.mode = L1_LOITER,
},

};
static const mission_t mission = 
{
.segments = missionSegments, 
.numSegments = sizeof(missionSegments) / sizeof(missionSegments[0]), 
};

const mission_t *get_mission(void)
{
return &mission;
}