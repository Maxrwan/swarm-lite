#include "ultrasonic.h"
#include "ultrasonic_math.h"
#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"

// How an HC-SR04 works: we send a 10 microsecond pulse on TRIG. The sensor sends a burst of sound
// and raises ECHO until the echo comes back. We time how long ECHO stays high.
// (ECHO is 5 V, so the board has the 2k/1k divider before the ESP32 pin.)

void ultrasonic_init(void)
{
    gpio_config_t t = {
        .pin_bit_mask = 1ULL << US_TRIG_GPIO,
        .mode         = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&t));
    gpio_set_level(US_TRIG_GPIO, 0);

    gpio_config_t e = {
        .pin_bit_mask = 1ULL << US_ECHO_GPIO,
        .mode         = GPIO_MODE_INPUT,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,   // an unplugged sensor reads "no echo", not random noise
    };
    ESP_ERROR_CHECK(gpio_config(&e));
}

int ultrasonic_read_mm(void)
{
    gpio_set_level(US_TRIG_GPIO, 0);
    esp_rom_delay_us(2);
    gpio_set_level(US_TRIG_GPIO, 1);
    esp_rom_delay_us(10);
    gpio_set_level(US_TRIG_GPIO, 0);

    int64_t t0 = esp_timer_get_time();
    while (gpio_get_level(US_ECHO_GPIO) == 0) {                 // wait for ECHO to go high
        if (esp_timer_get_time() - t0 > ULTRASONIC_TIMEOUT_US) return ULTRASONIC_NONE_MM;
    }
    int64_t rise = esp_timer_get_time();
    while (gpio_get_level(US_ECHO_GPIO) == 1) {                 // time how long it stays high
        if (esp_timer_get_time() - rise > ULTRASONIC_TIMEOUT_US) return ULTRASONIC_NONE_MM;
    }
    return us_echo_to_mm((int)(esp_timer_get_time() - rise));
}
