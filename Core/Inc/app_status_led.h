#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// Status LED patterns:
// - Idle: slow blink
// - Busy: fast blink
// - Error: double blink pattern

void app_status_led_init(void);

// Set/clear global error flag for indication.
void app_status_led_set_error(bool on);

// Call periodically from main loop.
void app_status_led_task(bool busy);

#ifdef __cplusplus
}
#endif
