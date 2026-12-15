// config.h - every number that might change lives here.
// (The professor hasn't fixed robot size or distances, so never hard-code these elsewhere.)
#pragma once

// ---------- Which board is this firmware for? ----------
// BOARD_PERF = the hand-wired perf board (the original pins).
// BOARD_PCB  = the single-sided PCB v2.0 (new pin map, see claude/pcb-v2-single-sided.md).
// Change the ONE line below when you move a robot between boards, then rebuild.
// (You can also override it at build time with -DROBOT_BOARD=BOARD_PCB.)
#define BOARD_PERF 1
#define BOARD_PCB  2
#ifndef ROBOT_BOARD
#define ROBOT_BOARD BOARD_PERF
#endif

#if ROBOT_BOARD == BOARD_PERF
  // Perf board wiring
  #define MOTOR_L_IN1_GPIO   4
  #define MOTOR_L_IN2_GPIO   5
  #define MOTOR_R_IN3_GPIO   6
  #define MOTOR_R_IN4_GPIO   7
  #define LINE_SENSOR_GPIOS  { 15, 16, 17, 18, 8, 9, 42, 41 }
  #define US_TRIG_GPIO       10
  #define US_ECHO_GPIO       11   // after the 2k/1k divider
  #define BUZZER_GPIO        21   // through Q1
  #define VBAT_SENSE_GPIO    1    // ADC1_CH0
#elif ROBOT_BOARD == BOARD_PCB
  // PCB v2.0 wiring
  #define MOTOR_L_IN1_GPIO   10
  #define MOTOR_L_IN2_GPIO   11
  #define MOTOR_R_IN3_GPIO   12
  #define MOTOR_R_IN4_GPIO   13
  #define LINE_SENSOR_GPIOS  { 21, 47, 1, 2, 42, 41, 40, 39 }
  #define US_TRIG_GPIO       15
  #define US_ECHO_GPIO       7    // after the 2k/1k divider
  #define BUZZER_GPIO        4    // through Q1
  #define VBAT_SENSE_GPIO    9    // ADC1_CH8
#else
  #error "ROBOT_BOARD must be BOARD_PERF or BOARD_PCB"
#endif

// ---------- Motors (MX1508 driver) ----------
// Board: ESP32-S3 (N16R8). These match the KiCad schematic (swarm_robot, nets MOTOR_L_IN1 etc.).
// Rules: avoid GPIO 0,3,45,46 (boot pins), 19-20 (USB), 26-37 (flash/PSRAM), 43-44 (serial).
// Pins (IN1 = left forward, IN2 = left reverse, IN3 = right forward, IN4 = right reverse)
// are chosen by ROBOT_BOARD at the top of this file.

#define MOTOR_PWM_FREQ_HZ  1000 // pulses per second (raise to ~20000 if motors whine)
#define MOTOR_PWM_BITS     10   // duty range 0..1023
#define MOTOR_DUTY_MAX     1023 // = (1 << MOTOR_PWM_BITS) - 1

// Motors are rated 3-12 V but the battery is up to 8.4 V, so we cap the duty
// to keep the *average* voltage around 3-4 V (about 40%). Raise carefully.
#define MOTOR_MAX_DUTY_PCT 40

// Set to -1 if a motor spins the wrong way (easier than rewiring).
#define MOTOR_L_DIR        1
#define MOTOR_R_DIR        1

// ---------- Line sensor (QTR-8RC, all 8 outputs) ----------
// Order = sensor OUT1..OUT8 across the board. Matches schematic nets LINE_S1..LINE_S8.
#define LINE_SENSOR_COUNT  8
// LINE_SENSOR_GPIOS is chosen by ROBOT_BOARD at the top of this file.

#define LINE_CHARGE_US     10   // how long we push each pin high to charge the sensor (microseconds)
#define LINE_TIMEOUT_US    2500 // stop waiting after this long; a reading this high means "very dark"

// Line position maths works on "darkness" values: 0 = bright floor .. 1000 = black tape.
#define LINE_NOISE_MAX     50   // darkness at or below this is ignored (floor is never perfectly 0)
#define LINE_SEEN_MIN      200  // at least one sensor must be above this, or we say "no line"

// ---------- Line following (P controller) ----------
// Speeds use the same -100..100 scale as motors_set().
#define LINE_BASE_SPEED    30   // forward speed when the line is centred (start LOW, raise later)
#define LINE_KP            12   // steering strength: speed change per ONE sensor-width of error.
                                // too low = misses turns, too high = wobbles. Tune on the real robot.
// Assumes sensor 1 is on the robot's LEFT. If the robot steers the wrong way, set this to -1.
#define LINE_STEER_DIR     1

// ---------- Calibration (done at every boot) ----------
// The sensor gives times in microseconds, the maths wants darkness 0..1000.
// At boot the robot watches each sensor for this long while YOU slide it by hand
// across the tape, so every sensor sees both bright floor and black tape.
#define LINE_CALIBRATE_MS      4000
#define LINE_CALIB_MIN_RANGE_US 150  // a sensor whose bright/dark readings differ by less than this is "not working"
#define NAV_START_DELAY_MS     3000  // after calibration: time to put the robot on the start line

// ---------- Junctions and stations ----------
// ASSUMPTION about the track: every decision point (junction or station) is marked by a
// tape bar that runs ACROSS the whole route, wide enough to cover most of the sensor array.
// If your tape layout is different, these numbers (and nav_fsm.c) are what to change.
#ifndef NAV_JUNCTIONS_ENABLED
#define NAV_JUNCTIONS_ENABLED  1     // 0 = plain line following only (good for the first test)
#endif
#define NAV_JUNCTION_DARK      500   // a sensor with darkness >= this counts as "on tape"
#define NAV_JUNCTION_SENSORS   6     // this many sensors on tape at once = we are on a bar
#define NAV_JUNCTION_CONFIRM   2     // ... for this many readings in a row (ignores one-off noise)
#define NAV_CROSS_MS           400   // after a node, ignore new bars for this long (so one bar = one node)
#define NAV_ADVANCE_MS         250   // before a turn, drive straight this long so the wheels are over the bar
#define NAV_TURN_SPEED         30    // pivot speed (-100..100 scale, same as motors_set)
#define NAV_TURN_TIMEOUT_MS    3000  // a turn that takes longer than this ends in SAFE_STOP
#define NAV_LOST_MS            500   // line missing for this long = SAFE_STOP (robot stays stopped)

// What to do at node 1, node 2, node 3 ... (counted from the start).
//   NAV_STRAIGHT / NAV_LEFT / NAV_RIGHT   go on / turn (the robot's own left/right)
//   NAV_STOP                              station: stop for good
//   NAV_FORK_LEFT / NAV_FORK_RIGHT        J1: stop and look ahead. Path clear -> go straight.
//                                         Path blocked -> take the bypass by turning that way.
//   NAV_MERGE_LEFT / NAV_MERGE_RIGHT      J2: if we came by the bypass, turn that way to rejoin;
//                                         if we came by the main line, just go straight.
//   NAV_ZONE_ENTRY                        shared lane: stop at this bar, ask the other robot for permission,
//                                         wait for the grant, then drive in. Never enters without a grant.
//   NAV_ZONE_EXIT                         bar at the end of the shared lane: tell the other robot we have left.
// Example with a bypass:  { NAV_FORK_LEFT, NAV_MERGE_RIGHT, NAV_STOP }
// Example with a lane:    { NAV_ZONE_ENTRY, NAV_ZONE_EXIT, NAV_STOP }
// After the last entry the robot stops. Default = stop at the first bar (easiest first test).
#ifndef NAV_ROUTE
#define NAV_ROUTE { NAV_STOP }
#endif

// ---------- Obstacle detection (HC-SR04, looks forward) ----------
#ifndef NAV_OBSTACLE_ENABLED
#define NAV_OBSTACLE_ENABLED   1
#endif
#define ULTRASONIC_PERIOD_MS   50    // measure this often (a measurement can block for several ms)
#define ULTRASONIC_TIMEOUT_US  6000  // no echo within this = nothing in range (about 1 m)
#define ULTRASONIC_NONE_MM     9999  // "nothing seen" value
#define OBSTACLE_STOP_MM       80    // something this close ahead = stop (while driving)
#define OBSTACLE_HYST_MM       30    // ...and it must be this much farther before we move again
#define OBSTACLE_CONFIRM       3     // this many close readings in a row before stopping
#define NAV_CLEAR_MS           500   // path must stay clear this long before we resume
#define NAV_FORK_BLOCKED_MM    250   // at a fork: something closer than this = main path is blocked
#define NAV_FORK_CHECK_MS      200   // at a fork: stand still and look for this long, then decide

// ---------- Shared lane (needs the wireless code; see zone_api.h) ----------
#define NAV_ZONE_TIMEOUT_MS    15000 // waiting this long for a grant = give up (SAFE_STOP)
// Only used by the FAKE comms stub (comms_stub.c), which is replaced by the real comms code once it exists.
// 0 = the stub NEVER grants (safe).  e.g. 2000 = the stub pretends a grant arrives after 2 s, so you can
// test the waiting logic with ONE robot and no wireless.  Set it back to 0 afterwards.
#define ZONE_STUB_GRANT_MS     0
