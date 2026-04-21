#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "app_config.h"

#ifdef __cplusplus
extern "C" {
#endif

void app_led_init(const app_led_levels_t *levels, bool enabled);
void app_led_set_enabled(bool on);
bool app_led_get_enabled(void);

void app_led_set_level_r(uint8_t pwm);
void app_led_set_level_g(uint8_t pwm);
void app_led_set_level_b(uint8_t pwm);
void app_led_set_level_w(uint8_t pwm);
void app_led_set_level_uv(uint8_t pwm);

app_led_levels_t app_led_get_levels(void);

// Pulse all enabled channels for duration_ms, then return to previous state.
void app_led_pulse(uint32_t duration_ms);
void app_led_task(void); // call from main loop

#ifdef __cplusplus
}
#endif
