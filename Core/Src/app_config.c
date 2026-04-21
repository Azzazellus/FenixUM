#include "app_config.h"

void app_config_set_defaults(app_config_t *cfg) {
  if (!cfg) return;
  cfg->magic = APP_CONFIG_MAGIC;
  cfg->version = APP_CONFIG_VERSION;
  cfg->reserved = 0;

  cfg->led.r = 0;
  cfg->led.g = 0;
  cfg->led.b = 0;
  cfg->led.w = 0;
  cfg->led.uv = 0;
  cfg->led_enabled_default = 0; // controller does nothing on boot
  cfg->reserved2[0] = cfg->reserved2[1] = cfg->reserved2[2] = 0;

  // --- Calibration defaults (WITHOUT driver microstep factor!) ---
  // Z: 400 steps/rev, screw 5 mm/rev => 80 steps/mm
  cfg->z_steps_per_mm_x1000 = 80000u;
  // X: 1600 steps/rev / 360 deg => 4.444444.. steps/deg
  cfg->x_steps_per_deg_x1000 = 4444u;

  cfg->dir_z_invert = 0;
  cfg->dir_x_invert = 0;
  cfg->reserved3 = 0;

  cfg->z_home_offset_mm = 0;

  // Bounce distance after homing switch hit
  cfg->z_jmp_mm = 0;

  // Limits
  cfg->z_max_mm = 200; // safe default

  // --- Motion defaults (PHYSICAL units) ---
  cfg->spd_z_mm_s = 50;     // mm/s
  cfg->acl_z_mm_s2 = 250;   // mm/s^2
  cfg->spd_x_deg_s = 300;   // deg/s
  cfg->acl_x_deg_s2 = 1000; // deg/s^2

  cfg->crc32 = 0;
}
