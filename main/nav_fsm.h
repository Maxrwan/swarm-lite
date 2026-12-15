// nav_fsm.h - the robot's local driving brain. Pure C (no ESP-IDF), so it runs on a PC for tests.
//
// Each loop you give it the 8 darkness values and the time; it gives back left/right motor speeds.
// It never touches hardware itself, and it never waits for wireless: stopping is a LOCAL decision.
#pragma once
#include <stdint.h>
#include "config.h"

typedef enum {
    NAV_STRAIGHT = 0, NAV_LEFT, NAV_RIGHT, NAV_STOP,
    NAV_FORK_LEFT, NAV_FORK_RIGHT,     // J1: look ahead; if blocked, bypass by turning this way
    NAV_MERGE_LEFT, NAV_MERGE_RIGHT,   // J2: if we came by the bypass, turn this way to rejoin
    NAV_ZONE_ENTRY, NAV_ZONE_EXIT      // shared lane: ask + wait for permission / say we have left
} nav_action_t;

typedef enum {
    NAV_IDLE = 0,    // waiting for nav_start()
    NAV_FOLLOW,      // following the line (P controller), watching for bars
    NAV_ADVANCE,     // on a turn node: drive straight a little so the wheels reach the bar
    NAV_TURN_LEAVE,  // pivoting: first until the middle sensors leave the tape
    NAV_TURN_FIND,   // pivoting: then until the middle sensors find the next tape
    NAV_FORK_CHECK,  // at a fork: standing still, looking ahead to decide main path or bypass
    NAV_ZONE_WAIT,   // stopped at the lane entry, waiting for permission from the other robot
    NAV_BLOCKED,     // something is close ahead: stopped; resumes by itself once the path is clear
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
    int      on_bypass;       // 1 while we are on the bypass (so the merge node knows to turn back)
    int      fork_dir;        // -1 / +1: which way the bypass turns
    int      fork_ticks, fork_votes;   // readings taken at the fork / how many said "blocked"
    int      in_zone;         // 1 from the moment we are granted the lane until the exit bar
    int      obs_confirm;     // consecutive "too close" readings
    int      clearing;        // 1 while the path has been clear since clear_since
    uint32_t clear_since;
} nav_t;

typedef struct {
    int left, right;   // -100..100, like motors_set()
    int zone_want;     // 1 while we are waiting for, or inside, the shared lane (0 = lane not needed)
} nav_out_t;

void       nav_init(nav_t *n);
void       nav_start(nav_t *n, uint32_t now_ms);
// front_mm = distance ahead from the ultrasonic sensor (ULTRASONIC_NONE_MM when nothing is seen).
// zone_granted / peer_alive come from the wireless code (zone_api.h). Wireless can only ever ALLOW
// entering the lane; it cannot override the obstacle stop, the line-loss stop or a SAFE_STOP.
nav_out_t  nav_step(nav_t *n, const uint16_t dark[LINE_SENSOR_COUNT], int front_mm,
                    int zone_granted, int peer_alive, uint32_t now_ms);
const char *nav_state_name(nav_state_t s);
