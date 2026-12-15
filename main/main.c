// main.c - line following + junctions/stations (one robot, no wireless yet).
//
// Boot order:  calibrate (you slide the robot over the tape)  ->  countdown  ->  drive.
// Everything is printed on the serial monitor so you can see WHY it did something.
#include <stdio.h>
#include "config.h"
#include "motors.h"
#include "line_sensor.h"
#include "ultrasonic.h"
#include "zone_api.h"
#include "line_calib_math.h"
#include "line_sensor_math.h"
#include "nav_fsm.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

void app_main(void)
{
    uint16_t raw[LINE_SENSOR_COUNT], dark[LINE_SENSOR_COUNT];
    line_calib_t calib;
    nav_t nav;

    motors_init();          // motors start stopped
    line_sensor_init();
    ultrasonic_init();
    comms_init();
    if (comms_is_stub()) printf("NOTE: wireless is a STUB (no real comms linked). Lane requests %s.\n",
                                ZONE_STUB_GRANT_MS > 0 ? "get a FAKE grant (testing only!)" : "are never granted");
    printf("\n=== SWARM-Lite robot: board=%s, junctions=%d ===\n",
           ROBOT_BOARD == BOARD_PCB ? "PCB" : "PERF", NAV_JUNCTIONS_ENABLED);

    // ---- 1. calibration ----
    printf("CALIBRATING for %d ms: slide the robot sideways across the tape NOW\n", LINE_CALIBRATE_MS);
    line_calib_reset(&calib);
    uint32_t t0 = now_ms();
    while (now_ms() - t0 < LINE_CALIBRATE_MS) {
        line_sensor_read_raw(raw);
        line_calib_update(&calib, raw);
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    for (int i = 0; i < LINE_SENSOR_COUNT; i++) {
        printf("  sensor %d: floor=%4u tape=%4u %s\n", i + 1, calib.lo[i], calib.hi[i],
               line_calib_sensor_ok(&calib, i) ? "ok" : "BAD (never saw both floor and tape?)");
    }
    if (!line_calib_ok(&calib)) {
        printf("CALIBRATION FAILED: robot stays stopped. Reset and sweep over the tape again.\n");
        while (1) vTaskDelay(pdMS_TO_TICKS(1000));      // motors are already off
    }

    // ---- 2. countdown ----
    printf("Place the robot on the start line.\n");
    for (int s = NAV_START_DELAY_MS / 1000; s > 0; s--) {
        printf("Starting in %d...\n", s);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }

    // ---- 3. drive ----
    nav_start(&nav, now_ms());
    nav_state_t last_state = nav.state;
    int last_node = nav.node;
    uint32_t last_print = 0, last_us = 0;
    int zone_was_wanted = 0;
    int front_mm = ULTRASONIC_NONE_MM;     // distance ahead, refreshed every ULTRASONIC_PERIOD_MS
    printf("GO\n");

    while (1) {
        uint32_t t = now_ms();
        line_sensor_read_raw(raw);
        line_raw_to_dark(&calib, raw, dark);
        if (t - last_us >= ULTRASONIC_PERIOD_MS) { last_us = t; front_mm = ultrasonic_read_mm(); }
        nav_out_t o = nav_step(&nav, dark, front_mm, comms_zone_granted(), comms_peer_alive(), t);
        motors_set(o.left, o.right);       // in STATION / SAFE_STOP this is (0, 0)

        // Tell the wireless side when we start/stop needing the shared lane.
        if (o.zone_want && !zone_was_wanted) comms_zone_request();
        if (!o.zone_want && zone_was_wanted) comms_zone_release();
        zone_was_wanted = o.zone_want;

        if (nav.state != last_state || nav.node != last_node) {
            printf("[%lu ms] state %s -> %s, node=%d\n", (unsigned long)t,
                   nav_state_name(last_state), nav_state_name(nav.state), nav.node);
            if (nav.state == NAV_SAFE_STOP && last_state != NAV_SAFE_STOP) comms_send_fault();
            last_state = nav.state;
            last_node = nav.node;
        }
        if (t - last_print >= 250) {       // printing is slow, so only 4 times a second
            last_print = t;
            printf("pos=%5d front=%4dmm motors L=%4d R=%4d dark:", line_position(dark, LINE_SENSOR_COUNT), front_mm, o.left, o.right);
            for (int i = 0; i < LINE_SENSOR_COUNT; i++) printf(" %4u", dark[i]);
            printf("\n");
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
