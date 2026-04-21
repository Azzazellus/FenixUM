#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "app_config.h"

#ifdef __cplusplus
extern "C" {
#endif

// Config is stored in STM32F401 flash sector 5 (0x08020000..0x0803FFFF).
// Linker script restricts firmware to the first 128 KiB so erasing sector 5 is safe.

bool app_nvm_load(app_config_t *out);
bool app_nvm_save(const app_config_t *cfg);

uint32_t app_nvm_crc32(const void *data, uint32_t len);

#ifdef __cplusplus
}
#endif
