// nav_fsm.h - the robot's local driving brain. Pure C (no ESP-IDF), so it runs on a PC for tests.
//
// Each loop you give it the 8 darkness values and the time; it gives back left/right motor speeds.
// It never touches hardware itself, and it never waits for wireless: stopping is a LOCAL decision.
#pragma once
#include <stdint.h>
#include "config.h"

typedef enum { NAV_STRAIGHT = 0, NAV_LEFT, NAV_RIGHT, NAV_STOP } nav_action_t;

typedef enum {
    NAV_IDLE = 0,    // waiting for nav_start()
    NAV_FOLLOW,      // following the line (P controller), watching for bars
    NAV_ADVANCE,     // on a turn node: drive straight a little so the wheels reach the bar
    NAV_TURN_LEAVE,  // pivoting: first until the middle sensors leave the tape
    NAV_TURN_FIND,   // pivoting: then until the middle sensors find the next tape
    NAV_STATION,     // reached a station: stopped for good (until reset)
    NAV_SAFE_STOP    // something went wrong (line lost, turn timed out): stopped, needs a reset
} nav_state_t;

typedef struct {
    nav_state_t state;
    int      node;            // how many bars we have handled so far
    int      turn_dir;        // -1 = pivot left, +1 = pivot right
    int      confirm;         // consecutive "on a bar" readings
    int      lost;            // 1 while the line is missing
    uint32_t lost_since;
    uint32_t t_enter;         // when the current state started
    uint32_t turn_start;      // when the turn started (for the timeout)
    uint32_t ignore_until;    // don't look for bars until this time
} nav_t;

typedef struct { int left, right; } nav_out_t;   // -100..100, like motors_set()

void       nav_init(nav_t *n);
void       nav_start(nav_t *n, uint32_t now_ms);
nav_out_t  nav_step(nav_t *n, const uint16_t dark[LINE_SENSOR_COUNT], uint32_t now_ms);
const char *nav_state_name(nav_state_t s);
