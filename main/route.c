#include "route.h"
#include "config.h"

static const nav_action_t s_route[] = NAV_ROUTE;   // edit the list in config.h

nav_action_t route_action(int node_index)
{
    int n = (int)(sizeof(s_route) / sizeof(s_route[0]));
    if (node_index < 0 || node_index >= n) return NAV_STOP;
    return s_route[node_index];
}
