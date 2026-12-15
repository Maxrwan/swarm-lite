// Host test for the navigation brain + calibration.
// Build+run (from the swarm-lite folder):
//   gcc -Wall -Wextra -Imain -DNAV_ROUTE='{NAV_STRAIGHT,NAV_RIGHT,NAV_LEFT,NAV_STOP,NAV_FORK_LEFT,NAV_MERGE_RIGHT,NAV_ZONE_ENTRY,NAV_ZONE_EXIT}'
//       tests/nav_test.c main/nav_fsm.c main/route.c -o /tmp/nav_test && /tmp/nav_test
#include <stdio.h>
#include <assert.h>
#include "nav_fsm.h"
#include "route.h"
#include "line_calib_math.h"
#include "ultrasonic_math.h"

static uint32_t t = 0;
static int front = ULTRASONIC_NONE_MM;        // what the ultrasonic sensor 'sees'; tests change it
static int granted = 0, alive = 1;          // what the wireless side says; tests change them
static nav_out_t tick(nav_t *n, const uint16_t *d) { t += 10; return nav_step(n, d, front, granted, alive, t); }
static void run_ms(nav_t *n, const uint16_t *d, int ms) { for (int i = 0; i < ms / 10; i++) tick(n, d); }

static uint16_t FLOOR[LINE_SENSOR_COUNT];                     // all 0: no line at all
static uint16_t LINE[LINE_SENSOR_COUNT];                      // line under the middle (pos 3500)
static uint16_t BAR[LINE_SENSOR_COUNT];                       // bar across all sensors
static uint16_t LEFTLINE[LINE_SENSOR_COUNT];                  // line under sensor 1 (far left)

static nav_t fresh(int node)
{
    nav_t n; nav_start(&n, t); n.node = node; return n;       // node = which route entry comes next
}

int main(void)
{
    for (int i = 0; i < LINE_SENSOR_COUNT; i++) { FLOOR[i] = 0; LINE[i] = 0; BAR[i] = 1000; LEFTLINE[i] = 0; }
    LINE[3] = LINE[4] = 1000;
    LEFTLINE[0] = 1000;

    // --- route list ---
    assert(route_action(0) == NAV_STRAIGHT && route_action(1) == NAV_RIGHT);
    assert(route_action(2) == NAV_LEFT && route_action(3) == NAV_STOP);
    assert(route_action(4) == NAV_FORK_LEFT && route_action(5) == NAV_MERGE_RIGHT);
    assert(route_action(6) == NAV_ZONE_ENTRY && route_action(7) == NAV_ZONE_EXIT);
    assert(route_action(8) == NAV_STOP && route_action(-1) == NAV_STOP);   // outside the list = stop

    // --- plain following ---
    { nav_t n = fresh(0);
      nav_out_t o = tick(&n, LINE);
      assert(n.state == NAV_FOLLOW && o.left == LINE_BASE_SPEED && o.right == LINE_BASE_SPEED);
      o = tick(&n, LEFTLINE);                                // line far left -> right wheel faster
      assert(o.right > o.left);
      puts("ok: following"); }

    // --- node 0 = STRAIGHT: counted once, keeps driving ---
    { nav_t n = fresh(0);
      tick(&n, BAR);                                         // 1st reading: not confirmed yet
      assert(n.node == 0);
      nav_out_t o = tick(&n, BAR);                           // 2nd reading: confirmed
      assert(n.node == 1 && n.state == NAV_FOLLOW && o.left > 0 && o.right > 0);
      run_ms(&n, BAR, 200);                                  // still on the same bar
      assert(n.node == 1);                                   // NOT counted again
      run_ms(&n, LINE, NAV_CROSS_MS + 50);                   // bar is behind us
      assert(n.node == 1 && n.state == NAV_FOLLOW);
      puts("ok: straight node counted once"); }

    // --- node 1 = RIGHT turn ---
    { nav_t n = fresh(1);
      tick(&n, BAR); nav_out_t o = tick(&n, BAR);
      assert(n.state == NAV_ADVANCE && n.node == 2 && o.left == LINE_BASE_SPEED && o.right == LINE_BASE_SPEED);
      run_ms(&n, BAR, NAV_ADVANCE_MS);                       // drive on until the wheels are over the bar
      o = tick(&n, BAR);
      assert(n.state == NAV_TURN_LEAVE);
      assert(o.left > 0 && o.right < 0);                     // pivot right: left forward, right back
      o = tick(&n, BAR);                                     // still on tape: keep leaving
      assert(n.state == NAV_TURN_LEAVE);
      tick(&n, FLOOR);                                       // middle left the tape
      assert(n.state == NAV_TURN_FIND);
      o = tick(&n, FLOOR);
      assert(o.left > 0 && o.right < 0);                     // still pivoting right
      tick(&n, LINE);                                        // found the new line
      assert(n.state == NAV_FOLLOW && n.node == 2);
      puts("ok: right turn"); }

    // --- node 2 = LEFT turn: opposite wheel directions ---
    { nav_t n = fresh(2);
      tick(&n, BAR); tick(&n, BAR);
      run_ms(&n, BAR, NAV_ADVANCE_MS + 10);
      nav_out_t o = tick(&n, FLOOR);
      assert(o.left < 0 && o.right > 0);
      tick(&n, LINE);
      assert(n.state == NAV_FOLLOW);
      puts("ok: left turn"); }

    // --- node 3 = STOP: station, motors off, stays there ---
    { nav_t n = fresh(3);
      tick(&n, BAR); nav_out_t o = tick(&n, BAR);
      assert(n.state == NAV_STATION && o.left == 0 && o.right == 0);
      o = tick(&n, LINE);
      assert(n.state == NAV_STATION && o.left == 0 && o.right == 0);
      puts("ok: station stop"); }

    // --- past the end of the route: stop, don't guess ---
    { nav_t n = fresh(10);
      tick(&n, BAR); tick(&n, BAR);
      assert(n.state == NAV_STATION);
      puts("ok: end of route stops"); }

    // --- line lost: motors off immediately, SAFE_STOP after NAV_LOST_MS, and it stays latched ---
    { nav_t n = fresh(0);
      nav_out_t o = tick(&n, FLOOR);
      assert(o.left == 0 && o.right == 0 && n.state == NAV_FOLLOW);
      run_ms(&n, FLOOR, NAV_LOST_MS + 20);
      assert(n.state == NAV_SAFE_STOP);
      o = tick(&n, LINE);
      assert(n.state == NAV_SAFE_STOP && o.left == 0 && o.right == 0);
      puts("ok: lost line -> SAFE_STOP (latched)"); }

    // --- brief dropout recovers ---
    { nav_t n = fresh(0);
      run_ms(&n, FLOOR, 100);
      nav_out_t o = tick(&n, LINE);
      assert(n.state == NAV_FOLLOW && o.left == LINE_BASE_SPEED);
      run_ms(&n, FLOOR, NAV_LOST_MS - 100);                  // a NEW dropout must start its own timer
      assert(n.state == NAV_FOLLOW);
      puts("ok: short dropout recovers"); }

    // --- turn that never finds the line times out ---
    { nav_t n = fresh(1);
      tick(&n, BAR); tick(&n, BAR);
      run_ms(&n, BAR, NAV_ADVANCE_MS + NAV_TURN_TIMEOUT_MS + 100);   // middle sensors stay on tape forever
      assert(n.state == NAV_SAFE_STOP);
      nav_t m = fresh(1);
      tick(&m, BAR); tick(&m, BAR);
      run_ms(&m, FLOOR, NAV_ADVANCE_MS + NAV_TURN_TIMEOUT_MS + 100); // never finds a line
      assert(m.state == NAV_SAFE_STOP);
      puts("ok: turn timeout -> SAFE_STOP"); }

    // --- a lone noisy reading is not a bar ---
    { nav_t n = fresh(0);
      tick(&n, BAR); tick(&n, LINE); tick(&n, BAR); tick(&n, LINE);
      assert(n.node == 0);
      puts("ok: one-off noise ignored"); }

    // --- calibration ---
    { line_calib_t c; line_calib_reset(&c);
      assert(!line_calib_ok(&c));
      uint16_t a[LINE_SENSOR_COUNT], b[LINE_SENSOR_COUNT], d[LINE_SENSOR_COUNT];
      for (int i = 0; i < LINE_SENSOR_COUNT; i++) { a[i] = 300; b[i] = 1300; }
      line_calib_update(&c, a); line_calib_update(&c, b);
      assert(line_calib_ok(&c));
      line_raw_to_dark(&c, a, d); assert(d[0] == 0);
      line_raw_to_dark(&c, b, d); assert(d[0] == 1000);
      uint16_t mid[LINE_SENSOR_COUNT]; for (int i = 0; i < LINE_SENSOR_COUNT; i++) mid[i] = 800;
      line_raw_to_dark(&c, mid, d); assert(d[3] == 500);
      uint16_t over[LINE_SENSOR_COUNT]; for (int i = 0; i < LINE_SENSOR_COUNT; i++) over[i] = 2500;
      line_raw_to_dark(&c, over, d); assert(d[0] == 1000);   // never above 1000
      line_calib_reset(&c); for (int i = 0; i < LINE_SENSOR_COUNT; i++) a[i] = 300;
      line_calib_update(&c, a); line_calib_update(&c, a);    // sensors that only ever saw floor
      assert(!line_calib_ok(&c));
      puts("ok: calibration"); }


    // --- ultrasonic maths ---
    assert(us_echo_to_mm(580) == 100);                       // 580 us -> 10 cm
    assert(us_echo_to_mm(0) == ULTRASONIC_NONE_MM && us_echo_to_mm(-5) == ULTRASONIC_NONE_MM);
    assert(us_echo_to_mm(100000) == ULTRASONIC_NONE_MM);     // far away is capped
    puts("ok: ultrasonic maths");

    // --- obstacle while driving: stop, then resume only after it stays gone ---
    { nav_t n = fresh(0); front = 50;
      nav_out_t o;
      tick(&n, LINE); tick(&n, LINE);
      assert(n.state == NAV_FOLLOW);                         // 2 close readings: not yet
      o = tick(&n, LINE);                                    // 3rd: stop
      assert(n.state == NAV_BLOCKED && o.left == 0 && o.right == 0);
      front = OBSTACLE_STOP_MM + 10;                         // a bit farther, but inside the hysteresis band
      run_ms(&n, LINE, NAV_CLEAR_MS + 50);
      assert(n.state == NAV_BLOCKED);
      front = ULTRASONIC_NONE_MM;                            // really gone
      run_ms(&n, LINE, NAV_CLEAR_MS - 50);
      assert(n.state == NAV_BLOCKED);                        // not long enough yet
      front = 50; tick(&n, LINE); front = ULTRASONIC_NONE_MM;   // it came back: the timer restarts
      run_ms(&n, LINE, NAV_CLEAR_MS - 50);
      assert(n.state == NAV_BLOCKED);
      run_ms(&n, LINE, 100);
      assert(n.state == NAV_FOLLOW);
      o = tick(&n, LINE);
      assert(o.left == LINE_BASE_SPEED);
      puts("ok: obstacle stop and resume"); }
    front = ULTRASONIC_NONE_MM;

    // --- one noisy close reading does not stop the robot ---
    { nav_t n = fresh(0);
      front = 40; tick(&n, LINE); front = ULTRASONIC_NONE_MM; tick(&n, LINE);
      front = 40; tick(&n, LINE); front = ULTRASONIC_NONE_MM; tick(&n, LINE);
      assert(n.state == NAV_FOLLOW);
      puts("ok: single close reading ignored"); }

    // --- fork (route entry 4 = FORK_LEFT), main path CLEAR: go straight ---
    { nav_t n = fresh(4);
      tick(&n, BAR); nav_out_t o = tick(&n, BAR);
      assert(n.state == NAV_FORK_CHECK && n.node == 5 && o.left == 0 && o.right == 0);
      run_ms(&n, BAR, NAV_FORK_CHECK_MS + 20);
      assert(n.state == NAV_FOLLOW && n.on_bypass == 0);
      o = tick(&n, LINE);
      assert(o.left > 0 && o.right > 0);
      puts("ok: fork, path clear -> straight"); }

    // --- fork, main path BLOCKED: take the bypass (turn left) ---
    { nav_t n = fresh(4); front = 150;                       // closer than NAV_FORK_BLOCKED_MM
      tick(&n, BAR); tick(&n, BAR);
      assert(n.state == NAV_FORK_CHECK);
      run_ms(&n, BAR, NAV_FORK_CHECK_MS + 20);
      assert(n.state == NAV_ADVANCE && n.on_bypass == 1 && n.turn_dir == -1);
      run_ms(&n, BAR, NAV_ADVANCE_MS + 10);
      nav_out_t o = tick(&n, FLOOR);
      assert(o.left < 0 && o.right > 0);                     // pivoting left
      tick(&n, LINE);
      assert(n.state == NAV_FOLLOW && n.on_bypass == 1);
      puts("ok: fork, path blocked -> bypass"); }
    front = ULTRASONIC_NONE_MM;

    // --- fork: a blocked reading in only a minority of readings does not trigger the bypass ---
    { nav_t n = fresh(4);
      tick(&n, BAR); tick(&n, BAR);
      front = 100; tick(&n, BAR); front = ULTRASONIC_NONE_MM;
      run_ms(&n, BAR, NAV_FORK_CHECK_MS + 20);
      assert(n.state == NAV_FOLLOW && n.on_bypass == 0);
      puts("ok: fork needs a majority"); }

    // --- merge (route entry 5 = MERGE_RIGHT) ---
    { nav_t n = fresh(5); n.on_bypass = 1;                   // we came by the bypass
      tick(&n, BAR); tick(&n, BAR);
      assert(n.state == NAV_ADVANCE && n.turn_dir == +1 && n.on_bypass == 0);
      nav_t m = fresh(5);                                    // we came by the main line
      tick(&m, BAR); tick(&m, BAR);
      assert(m.state == NAV_FOLLOW && m.node == 6);
      puts("ok: merge turns only after a bypass"); }

    // --- obstacle sitting right at the fork bar: the fork logic runs first, so we bypass it ---
    { nav_t n = fresh(4); front = 60;
      tick(&n, BAR); tick(&n, BAR);
      assert(n.state == NAV_FORK_CHECK);
      run_ms(&n, BAR, NAV_FORK_CHECK_MS + 20);
      assert(n.state == NAV_ADVANCE);
      puts("ok: fork has priority over obstacle stop"); }
    front = ULTRASONIC_NONE_MM;

    // --- shared lane: stop at the entry bar and wait; NEVER move without a grant ---
    granted = 0; alive = 1;
    { nav_t n = fresh(6);
      tick(&n, BAR); nav_out_t o = tick(&n, BAR);
      assert(n.state == NAV_ZONE_WAIT && o.left == 0 && o.right == 0 && o.zone_want == 1);
      for (int i = 0; i < 300; i++) {                         // 3 s with no grant: stays put, keeps asking
          o = tick(&n, LINE);
          assert(n.state == NAV_ZONE_WAIT && o.left == 0 && o.right == 0 && o.zone_want == 1);
      }
      granted = 1;                                            // permission arrives
      o = tick(&n, LINE);
      assert(n.state == NAV_FOLLOW && n.in_zone == 1 && o.zone_want == 1);
      o = tick(&n, LINE);
      assert(o.left == LINE_BASE_SPEED && o.right == LINE_BASE_SPEED);   // now it drives in
      puts("ok: lane entry waits for a grant"); }
    granted = 0;

    // --- waiting: link lost -> do NOT enter, stop, and stop asking ---
    { nav_t n = fresh(6);
      tick(&n, BAR); tick(&n, BAR);
      alive = 0; granted = 1;                                 // even a "grant" is ignored when the peer is gone
      nav_out_t o = tick(&n, LINE);
      assert(n.state == NAV_SAFE_STOP && o.left == 0 && o.right == 0 && o.zone_want == 0);
      puts("ok: link lost while waiting -> SAFE_STOP, lane request dropped"); }
    alive = 1; granted = 0;

    // --- waiting too long -> give up ---
    { nav_t n = fresh(6);
      tick(&n, BAR); tick(&n, BAR);
      run_ms(&n, LINE, NAV_ZONE_TIMEOUT_MS + 50);
      assert(n.state == NAV_SAFE_STOP);
      puts("ok: no grant before timeout -> SAFE_STOP"); }

    // --- inside the lane: losing the link does NOT stop us in the middle of it ---
    { nav_t n = fresh(7); n.in_zone = 1;
      alive = 0;
      nav_out_t o = tick(&n, LINE);
      assert(n.state == NAV_FOLLOW && o.left > 0 && o.zone_want == 1);
      alive = 1;
      puts("ok: link loss inside the lane keeps driving out"); }

    // --- exit bar: lane released exactly here ---
    { nav_t n = fresh(7); n.in_zone = 1;
      tick(&n, BAR); nav_out_t o = tick(&n, BAR);
      assert(n.node == 8 && n.in_zone == 0 && n.state == NAV_FOLLOW);
      assert(o.zone_want == 0 && o.left > 0);
      puts("ok: exit bar releases the lane"); }

    // --- stopped inside the lane (line lost): still counts as occupying it ---
    { nav_t n = fresh(7); n.in_zone = 1;
      run_ms(&n, FLOOR, NAV_LOST_MS + 50);
      nav_out_t o = tick(&n, FLOOR);
      assert(n.state == NAV_SAFE_STOP && o.zone_want == 1);
      puts("ok: stopped inside the lane still holds it"); }

    // --- obstacle stop still applies inside the lane (wireless cannot override it) ---
    { nav_t n = fresh(7); n.in_zone = 1; front = 40;
      tick(&n, LINE); tick(&n, LINE); tick(&n, LINE);
      assert(n.state == NAV_BLOCKED);
      front = ULTRASONIC_NONE_MM;
      puts("ok: obstacle stop works inside the lane"); }

    puts("ALL NAV CHECKS PASSED");
    return 0;
}
