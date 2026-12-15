// comms_stub.c - FAKE communication so the navigation can be tested with ONE robot.
// Every function is "weak": once comms.c defines the real one, the real one wins automatically.
// With ZONE_STUB_GRANT_MS = 0 (the default) this stub never grants anything, which is the safe answer.
#include "zone_api.h"
#include "config.h"
#include "esp_timer.h"

static int     s_requested = 0;
static int64_t s_request_us = 0;

__attribute__((weak)) void comms_init(void) {}

__attribute__((weak)) void comms_zone_request(void)
{
    if (!s_requested) { s_requested = 1; s_request_us = esp_timer_get_time(); }
}

__attribute__((weak)) int comms_zone_granted(void)
{
    return ZONE_STUB_GRANT_MS > 0 && s_requested &&
           (esp_timer_get_time() - s_request_us) / 1000 >= ZONE_STUB_GRANT_MS;
}

__attribute__((weak)) void comms_zone_release(void) { s_requested = 0; }
__attribute__((weak)) int  comms_peer_alive(void)   { return ZONE_STUB_GRANT_MS > 0; }
__attribute__((weak)) void comms_send_fault(void)   {}
__attribute__((weak)) int  comms_is_stub(void)      { return 1; }
