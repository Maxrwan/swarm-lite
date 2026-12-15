#include "nav_fsm.h"
#include "line_sensor_math.h"
#include "line_follow_math.h"
#include "route.h"

static nav_out_t out(int l, int r) { nav_out_t o = { l, r }; return o; }

static void enter(nav_t *n, nav_state_t s, uint32_t now) { n->state = s; n->t_enter = now; }

#if NAV_JUNCTIONS_ENABLED
// how many sensors are on tape
static int on_tape_count(const uint16_t d[])
{
    int c = 0;
    for (int i = 0; i < LINE_SENSOR_COUNT; i++) if (d[i] >= NAV_JUNCTION_DARK) c++;
    return c;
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
}

void nav_start(nav_t *n, uint32_t now_ms)
{
    nav_init(n);
    enter(n, NAV_FOLLOW, now_ms);
}

nav_out_t nav_step(nav_t *n, const uint16_t dark[LINE_SENSOR_COUNT], uint32_t now)
{
    int pivot = NAV_TURN_SPEED;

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
            case NAV_LEFT:
            case NAV_RIGHT:
                n->turn_dir = (a == NAV_LEFT) ? -1 : +1;
                enter(n, NAV_ADVANCE, now);
                return out(LINE_BASE_SPEED, LINE_BASE_SPEED);
            case NAV_STOP:
            default:
                enter(n, NAV_STATION, now);
                return out(0, 0);
            }
        }
#endif
        int l, r;
        line_follow_p(pos, &l, &r);
        return out(l, r);
    }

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
            n->confirm = 0;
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

const char *nav_state_name(nav_state_t s)
{
    switch (s) {
    case NAV_IDLE:       return "IDLE";
    case NAV_FOLLOW:     return "FOLLOW";
    case NAV_ADVANCE:    return "ADVANCE";
    case NAV_TURN_LEAVE: return "TURN_LEAVE";
    case NAV_TURN_FIND:  return "TURN_FIND";
    case NAV_STATION:    return "STATION";
    case NAV_SAFE_STOP:  return "SAFE_STOP";
    default:             return "?";
    }
}
