// ultrasonic_math.h - pure maths (no ESP-IDF), so we can test it on a PC.
#pragma once
#include "config.h"

// HC-SR04: the ECHO pin stays HIGH for as long as the sound took to go out and come back.
// Sound travels about 58 microseconds per centimetre for that round trip.
// So distance in mm = echo_us * 10 / 58.  Zero/negative or too far = "nothing seen".
static inline int us_echo_to_mm(int echo_us)
{
    if (echo_us <= 0) return ULTRASONIC_NONE_MM;
    int mm = (echo_us * 10) / 58;
    return mm > ULTRASONIC_NONE_MM ? ULTRASONIC_NONE_MM : mm;
}
