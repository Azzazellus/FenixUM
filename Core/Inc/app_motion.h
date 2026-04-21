#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "app_config.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  AXIS_Z = 0,
  AXIS_X = 1,
} app_axis_t;

typedef enum {
  MOT_OK = 0,
  MOT_BUSY,
  MOT_ERR_LIMIT,
  MOT_ERR_HOME,
} app_motion_status_t;

void app_motion_init(const app_config_t *cfg);

// Position getters (user units)
int32_t app_motion_get_z_mm(void);
int32_t app_motion_get_x_deg(void);

// Extra telemetry/config for STATUS
int32_t app_motion_get_z_steps(void);
int32_t app_motion_get_x_steps(void);
int32_t app_motion_get_z_target_mm(void);
int32_t app_motion_get_x_target_deg(void);
int32_t app_motion_get_z_target_steps(void);
int32_t app_motion_get_x_target_steps(void);
bool app_motion_get_limit_z(void);
bool app_motion_get_z_homed(void);

// Calibration (scaled by 1000)
uint32_t app_motion_get_z_steps_per_mm_x1000(void);
uint32_t app_motion_get_x_steps_per_deg_x1000(void);
uint8_t app_motion_get_dir_z_invert(void);
uint8_t app_motion_get_dir_x_invert(void);

// Set calibration (applied immediately)
void app_motion_set_z_steps_per_mm_x1000(uint32_t v);
void app_motion_set_x_steps_per_deg_x1000(uint32_t v);
void app_motion_set_dir_z_invert(uint8_t inv);
void app_motion_set_dir_x_invert(uint8_t inv);

// Set current position (zeroing)
void app_motion_set_z_zero(void);
void app_motion_set_x_zero(void);

// Limits
void app_motion_set_z_max_mm(int32_t max_mm);
int32_t app_motion_get_z_max_mm(void);

// Homing bounce distance (mm)
void app_motion_set_z_jmp_mm(uint32_t mm);
uint32_t app_motion_get_z_jmp_mm(void);

// Speed/accel setters (PHYSICAL units)
void app_motion_set_spd_z_mm_s(uint32_t v);
void app_motion_set_acl_z_mm_s2(uint32_t a);
void app_motion_set_spd_x_deg_s(uint32_t v);
void app_motion_set_acl_x_deg_s2(uint32_t a);

uint32_t app_motion_get_spd_z_mm_s(void);
uint32_t app_motion_get_acl_z_mm_s2(void);
uint32_t app_motion_get_spd_x_deg_s(void);
uint32_t app_motion_get_acl_x_deg_s2(void);

// Derived speeds in steps/s (for debug/status)
uint32_t app_motion_get_spd_z_steps_s(void);
uint32_t app_motion_get_acl_z_steps_s2(void);
uint32_t app_motion_get_spd_x_steps_s(void);
uint32_t app_motion_get_acl_x_steps_s2(void);

// Move commands (absolute and relative, user units)
app_motion_status_t app_motion_move_z_abs_mm(int32_t z_mm);
app_motion_status_t app_motion_move_z_rel_mm(int32_t dz_mm);
app_motion_status_t app_motion_move_x_abs_deg(int32_t x_deg);
app_motion_status_t app_motion_move_x_rel_deg(int32_t dx_deg);

// Homing: Z searches LIMIT_Z, X simply zeroes.
app_motion_status_t app_motion_home(void);

// Emergency/soft stop: stops step generation immediately and keeps current position.
void app_motion_stop_all(void);
void app_motion_stop_z(void);
void app_motion_stop_x(void);

// must be called from HAL_TIM_OC_DelayElapsedCallback
void app_motion_on_tim_oc(uint32_t tim_channel);

bool app_motion_is_busy(void);

#ifdef __cplusplus
}
#endif
