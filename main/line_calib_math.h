// line_calib_math.h - pure maths (no ESP-IDF), so we can test it on a PC.
#pragma once
#include <stdint.h>
#include "config.h"

// For each sensor we remember the SMALLEST raw time (bright floor) and the LARGEST (dark tape)
// seen during calibration, then scale every later reading into 0..1000 between those two.
typedef struct {
    uint16_t lo[LINE_SENSOR_COUNT];
    uint16_t hi[LINE_SENSOR_COUNT];
} line_calib_t;

static inline void line_calib_reset(line_calib_t *c)
{
    for (int i = 0; i < LINE_SENSOR_COUNT; i++) { c->lo[i] = 0xFFFF; c->hi[i] = 0; }
}

static inline void line_calib_update(line_calib_t *c, const uint16_t raw[])
{
    for (int i = 0; i < LINE_SENSOR_COUNT; i++) {
        if (raw[i] < c->lo[i]) c->lo[i] = raw[i];
        if (raw[i] > c->hi[i]) c->hi[i] = raw[i];
    }
}

// 1 if sensor i saw a big enough difference between floor and tape.
static inline int line_calib_sensor_ok(const line_calib_t *c, int i)
{
    return c->hi[i] >= c->lo[i] && (c->hi[i] - c->lo[i]) >= LINE_CALIB_MIN_RANGE_US;
}

// 1 only if ALL sensors are ok.
static inline int line_calib_ok(const line_calib_t *c)
{
    for (int i = 0; i < LINE_SENSOR_COUNT; i++)
        if (!line_calib_sensor_ok(c, i)) return 0;
    return 1;
}

// raw microseconds -> darkness 0 (floor) .. 1000 (tape)
static inline void line_raw_to_dark(const line_calib_t *c, const uint16_t raw[], uint16_t dark[])
{
    for (int i = 0; i < LINE_SENSOR_COUNT; i++) {
        int lo = c->lo[i], hi = c->hi[i], range = hi - lo;
        if (range <= 0 || raw[i] <= lo) { dark[i] = 0; continue; }
        if (raw[i] >= hi)               { dark[i] = 1000; continue; }
        dark[i] = (uint16_t)(((raw[i] - lo) * 1000L) / range);
    }
}
