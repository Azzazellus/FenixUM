#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Persistent configuration stored in flash.
// Keep it small and aligned to 32-bit words.

typedef struct {
  uint8_t r;   // 0..255
  uint8_t g;   // 0..255
  uint8_t b;   // 0..255
  uint8_t w;   // 0..255
  uint8_t uv;  // 0..255
} app_led_levels_t;

typedef struct {
  uint32_t magic;     // 'FEN1'
  uint16_t version;   // config version
  uint16_t reserved;

  // --- LED ---
  app_led_levels_t led;
  uint8_t led_enabled_default; // 0/1, applied on boot (we keep 0 = do nothing)
  uint8_t reserved2[3];

  // --- Calibration ---
  // steps per mm/deg scaled by 1000 to keep precision without float in NVM.
  // Example: 80.645 steps/mm => 80645
  uint32_t z_steps_per_mm_x1000;
  uint32_t x_steps_per_deg_x1000;

  // Direction inversion flags (0 = normal, 1 = invert DIR pin)
  uint8_t dir_z_invert;
  uint8_t dir_x_invert;
  uint16_t reserved3;

  // Homing offset after hitting LIMIT_Z (can be 0)
  int32_t z_home_offset_mm;

  // Bounce distance after hitting LIMIT_Z during HOME (move away from switch)
  // Command: JMP_xx  (mm)
  uint32_t z_jmp_mm;

  // --- Limits ---
  int32_t z_max_mm; // maximum allowed Z position in mm (>=0)

  // --- Motion profile (PHYSICAL UNITS) ---
  // Z: mm/s and mm/s^2
  uint32_t spd_z_mm_s;
  uint32_t acl_z_mm_s2;

  // X: deg/s and deg/s^2
  uint32_t spd_x_deg_s;
  uint32_t acl_x_deg_s2;

  uint32_t crc32; // CRC over all fields except crc32
} app_config_t;

#define APP_CONFIG_MAGIC 0x314E4546u // 'FEN1' little-endian
#define APP_CONFIG_VERSION 0x0003u

void app_config_set_defaults(app_config_t *cfg);

#ifdef __cplusplus
}
#endif
