// zone_api.h - what the navigation needs from the wireless code (comms.c, written by the teammate).
//
// The real versions go in comms.c (a normal definition overrides the weak stubs in comms_stub.c).
// RULES for the real code:
//   * never block: these are called from the 100 Hz drive loop
//   * comms_zone_granted() returns 1 ONLY for a valid, current grant for THIS robot.
//     On any doubt (timeout, link loss, stale/duplicate message) it returns 0.
//   * comms_peer_alive() returns 1 only while heartbeats from the other robot are arriving.
#pragma once

void comms_init(void);
void comms_zone_request(void);   // we want to enter the shared lane (called once when we start waiting)
int  comms_zone_granted(void);   // 1 = we may enter, 0 = we may not
void comms_zone_release(void);   // we have left the lane (or gave up waiting)
int  comms_peer_alive(void);     // 1 = other robot is talking to us
void comms_send_fault(void);     // we entered SAFE_STOP: tell the other robot
int  comms_is_stub(void);        // the real comms.c defines this and returns 0
