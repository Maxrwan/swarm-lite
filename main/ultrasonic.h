#pragma once
#include "config.h"

// Call once at startup.
void ultrasonic_init(void);

// One measurement. Returns the distance ahead in mm, or ULTRASONIC_NONE_MM if no echo came back.
// Blocks for up to about 2 x ULTRASONIC_TIMEOUT_US when nothing is in range.
int ultrasonic_read_mm(void);
