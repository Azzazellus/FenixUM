#pragma once

#include <stdint.h>

#include "app_config.h"

#ifdef __cplusplus
extern "C" {
#endif

void app_cmd_init(app_config_t *cfg);

// Call from USB CDC receive callback (ISR context)
void app_cmd_on_rx(const uint8_t *data, uint32_t len);

// Call frequently from main loop
void app_cmd_task(void);

#ifdef __cplusplus
}
#endif
