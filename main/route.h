#pragma once
#include "nav_fsm.h"

// What the robot should do at node number node_index (0 = first bar it meets).
// Beyond the end of the route list it returns NAV_STOP (stop rather than guess).
nav_action_t route_action(int node_index);
