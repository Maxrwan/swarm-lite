// line_follow_math.h - pure maths (no ESP-IDF), so we can test it on a PC.
#pragma once
#include "config.h"
#include "line_sensor_math.h"

// P controller: turns the line position into left/right motor speeds.
//
// position = result of line_position(): 0..7000, 3500 = centred, -1 = no line.
// Returns 0 on success (left/right are filled in), or -1 if there is no line.
// On -1 the caller must STOP the motors (a local safety decision, no guessing).
//
// How it works:
//   error      = position - centre.   Negative = line is on the left, positive = on the right.
//   correction = error * KP / 1000.   (1000 = one sensor spacing, so KP is "speed per sensor-width")
//   Line on the right -> left wheel faster, right wheel slower -> the robot turns right.
static inline int line_follow_p(int position, int *left, int *right)
{
    if (position < 0) return -1;

    int centre = ((LINE_SENSOR_COUNT - 1) * 1000) / 2;       // 3500 for 8 sensors
    int error = position - centre;
    int correction = (error * LINE_KP * LINE_STEER_DIR) / 1000;

    int l = LINE_BASE_SPEED + correction;
    int r = LINE_BASE_SPEED - correction;
    // stay inside the motors_set() limits
    if (l > 100)  l = 100;
    if (l < -100) l = -100;
    if (r > 100)  r = 100;
    if (r < -100) r = -100;
    *left = l;
    *right = r;
    return 0;
}
