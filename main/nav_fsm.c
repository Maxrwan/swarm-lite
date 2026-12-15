#include "nav_fsm.h"
#include "line_sensor_math.h"
#include "line_follow_math.h"
#include "route.h"

static nav_out_t out(int l, int r) { nav_out_t o = { l, r, 0 }; return o; }

static void enter(nav_t *n, nav_state_t s, uint32_t now) { n->state = s; n->t_enter = now; }

#if NAV_JUNCTIONS_ENABLED
// how many sensors are on tape
static int on_tape_count(const uint16_t d[])
{
    int c = 0;
    for (int i = 0; i < LINE_SENSOR_COUNT; i++) if (d[i] >= NAV_JUNCTION_DARK) c++;
    return c;
}

// Start a turn at a bar: first drive on a little so the wheels reach the bar, then pivot.
// dir: -1 = turn left, +1 = turn right.
static nav_out_t start_turn(nav_t *n, int dir, uint32_t now)
{
    n->turn_dir = dir;
    enter(n, NAV_ADVANCE, now);
    return out(LINE_BASE_SPEED, LINE_BASE_SPEED);
}
#endif

// is either of the two middle sensors on tape?
static int centre_on_tape(const uint16_t d[])
{
    int a = LINE_SENSOR_COUNT / 2 - 1, b = LINE_SENSOR_COUNT / 2;
    return d[a] >= NAV_JUNCTION_DARK || d[b] >= NAV_JUNCTION_DARK;
}

void nav_init(nav_t *n)
{
    n->state = NAV_IDLE; n->node = 0; n->turn_dir = 0; n->confirm = 0;
    n->lost = 0; n->lost_since = 0; n->t_enter = 0; n->turn_start = 0; n->ignore_until = 0;
    n->on_bypass = 0; n->in_zone = 0; n->fork_dir = 0; n->fork_ticks = 0; n->fork_votes = 0;
    n->obs_confirm = 0; n->clearing = 0; n->clear_since = 0;
}

void nav_start(nav_t *n, uint32_t now_ms)
{
    nav_init(n);
    enter(n, NAV_FOLLOW, now_ms);
}

static nav_out_t nav_step_core(nav_t *n, const uint16_t dark[LINE_SENSOR_COUNT], int front_mm,
                               int zone_granted, int peer_alive, uint32_t now)
{
    int pivot = NAV_TURN_SPEED;
    (void)front_mm;   // unused when obstacle handling is switched off

    switch (n->state) {

    case NAV_FOLLOW: {
        int pos = line_position(dark, LINE_SENSOR_COUNT);
        if (pos < 0) {                       // no line under us: stop; give up if it lasts
            if (!n->lost) { n->lost = 1; n->lost_since = now; }
            if (now - n->lost_since >= NAV_LOST_MS) enter(n, NAV_SAFE_STOP, now);
            return out(0, 0);
        }
        n->lost = 0;

#if NAV_JUNCTIONS_ENABLED
        if (now >= n->ignore_until && on_tape_count(dark) >= NAV_JUNCTION_SENSORS) n->confirm++;
        else n->confirm = 0;

        if (n->confirm >= NAV_JUNCTION_CONFIRM) {
            n->confirm = 0;
            nav_action_t a = route_action(n->node);
            n->node++;
            switch (a) {
            case NAV_STRAIGHT:
                n->ignore_until = now + NAV_CROSS_MS;   // keep following; don't count this bar twice
                break;
            case NAV_LEFT:  return start_turn(n, -1, now);
            case NAV_RIGHT: return start_turn(n, +1, now);

            case NAV_FORK_LEFT:
            case NAV_FORK_RIGHT:                        // stand still and look ahead before deciding
                n->fork_dir = (a == NAV_FORK_LEFT) ? -1 : +1;
                n->fork_ticks = 0; n->fork_votes = 0;
                enter(n, NAV_FORK_CHECK, now);
                return out(0, 0);

            case NAV_MERGE_LEFT:
            case NAV_MERGE_RIGHT:
                if (n->on_bypass) {                     // we came round by the bypass: rejoin the main line
                    n->on_bypass = 0;
                    return start_turn(n, (a == NAV_MERGE_LEFT) ? -1 : +1, now);
                }
                n->ignore_until = now + NAV_CROSS_MS;   // came by the main line: nothing to do
                break;

            case NAV_ZONE_ENTRY:                        // never drive in without permission
                enter(n, NAV_ZONE_WAIT, now);
                return out(0, 0);

            case NAV_ZONE_EXIT:                         // we are out of the lane
                n->in_zone = 0;
                n->ignore_until = now + NAV_CROSS_MS;
                break;

            case NAV_STOP:
            default:
                enter(n, NAV_STATION, now);
                return out(0, 0);
            }
        }
#endif

#if NAV_OBSTACLE_ENABLED
        // Local safety: something close ahead = stop. No wireless involved.
        if (front_mm < OBSTACLE_STOP_MM) n->obs_confirm++;
        else n->obs_confirm = 0;
        if (n->obs_confirm >= OBSTACLE_CONFIRM) {
            n->obs_confirm = 0; n->clearing = 0;
            enter(n, NAV_BLOCKED, now);
            return out(0, 0);
        }
#endif
        int l, r;
        line_follow_p(pos, &l, &r);
        return out(l, r);
    }

    case NAV_FORK_CHECK:       // standing still at J1: is the main path blocked?
        n->fork_ticks++;
        if (front_mm < NAV_FORK_BLOCKED_MM) n->fork_votes++;
        if (now - n->t_enter >= NAV_FORK_CHECK_MS) {
            if (n->fork_votes * 2 > n->fork_ticks) {   // blocked in most readings: take the bypass
                n->on_bypass = 1;
#if NAV_JUNCTIONS_ENABLED
                return start_turn(n, n->fork_dir, now);
#endif
            }
            n->ignore_until = now + NAV_CROSS_MS;      // clear: carry straight on
            n->confirm = 0; n->obs_confirm = 0;
            enter(n, NAV_FOLLOW, now);
        }
        return out(0, 0);

    case NAV_ZONE_WAIT:        // stopped at the lane entry; only a valid grant lets us in
        if (!peer_alive || now - n->t_enter >= NAV_ZONE_TIMEOUT_MS) {   // link lost / no answer: do NOT enter
            enter(n, NAV_SAFE_STOP, now);
            return out(0, 0);
        }
        if (zone_granted) {
            n->in_zone = 1;
            n->ignore_until = now + NAV_CROSS_MS;
            n->confirm = 0; n->obs_confirm = 0;
            enter(n, NAV_FOLLOW, now);
        }
        return out(0, 0);

    case NAV_BLOCKED:          // stopped for an obstacle; resume when it stays gone
        if (front_mm >= OBSTACLE_STOP_MM + OBSTACLE_HYST_MM) {
            if (!n->clearing) { n->clearing = 1; n->clear_since = now; }
            if (now - n->clear_since >= NAV_CLEAR_MS) {
                n->clearing = 0; n->lost = 0; n->confirm = 0; n->obs_confirm = 0;
                enter(n, NAV_FOLLOW, now);
            }
        } else {
            n->clearing = 0;
        }
        return out(0, 0);

    case NAV_ADVANCE:
        if (now - n->t_enter >= NAV_ADVANCE_MS) {
            n->turn_start = now;
            enter(n, NAV_TURN_LEAVE, now);
            return out(n->turn_dir * pivot, -n->turn_dir * pivot);
        }
        return out(LINE_BASE_SPEED, LINE_BASE_SPEED);

    case NAV_TURN_LEAVE:
    case NAV_TURN_FIND:
        if (now - n->turn_start >= NAV_TURN_TIMEOUT_MS) { enter(n, NAV_SAFE_STOP, now); return out(0, 0); }

        if (n->state == NAV_TURN_LEAVE && !centre_on_tape(dark)) enter(n, NAV_TURN_FIND, now);
        else if (n->state == NAV_TURN_FIND && centre_on_tape(dark)) {
            n->ignore_until = now + NAV_CROSS_MS;
            n->confirm = 0; n->obs_confirm = 0;
            enter(n, NAV_FOLLOW, now);
            return out(0, 0);
        }
        // turn right (+1): left wheel forward, right wheel back
        return out(n->turn_dir * pivot, -n->turn_dir * pivot);

    case NAV_IDLE:
    case NAV_STATION:
    case NAV_SAFE_STOP:
    default:
        return out(0, 0);
    }
}

nav_out_t nav_step(nav_t *n, const uint16_t dark[LINE_SENSOR_COUNT], int front_mm,
                   int zone_granted, int peer_alive, uint32_t now)
{
    nav_out_t o = nav_step_core(n, dark, front_mm, zone_granted, peer_alive, now);
    // Still "using" the lane while waiting, and while physically inside it (even if we stopped there).
    o.zone_want = (n->state == NAV_ZONE_WAIT) || n->in_zone;
    return o;
}

const char *nav_state_name(nav_state_t s)
{
    switch (s) {
    case NAV_IDLE:       return "IDLE";
    case NAV_FOLLOW:     return "FOLLOW";
    case NAV_FORK_CHECK: return "FORK_CHECK";
    case NAV_BLOCKED:    return "BLOCKED";
    case NAV_ZONE_WAIT:  return "ZONE_WAIT";
    case NAV_ADVANCE:    return "ADVANCE";
    case NAV_TURN_LEAVE: return "TURN_LEAVE";
    case NAV_TURN_FIND:  return "TURN_FIND";
    case NAV_STATION:    return "STATION";
    case NAV_SAFE_STOP:  return "SAFE_STOP";
    default:             return "?";
    }
}
