#include "app_motion.h"

#include <math.h>
#include <stdlib.h>

#include "gpio.h"
#include "main.h"
#include "tim.h"

// Calibration coefficients (persisted in NVM)
// Stored as x1000 for precision.
static uint32_t z_steps_per_mm_x1000 = 80000u; // 80.000 steps/mm default
static uint32_t x_steps_per_deg_x1000 = 4444u; // 4.444 steps/deg default

static uint8_t dir_z_invert = 0;
static uint8_t dir_x_invert = 0;

// Timer (TIM3) tick frequency
static uint32_t tim3_clk_hz = 84000000u;

typedef struct {
  volatile int32_t pos_steps;
  int32_t target_steps;
  int32_t dir; // +1 or -1
  uint32_t remaining;

  float v;     // current speed, steps/s
  float vmax;  // max speed, steps/s
  float a;     // acceleration, steps/s^2

  bool active;
  bool homing;
  bool toggle_state;
  uint32_t next_ccr;

  uint32_t max_steps_guard; // used during homing
} axis_state_t;

static axis_state_t z = {0};
static axis_state_t x = {0};

// "Homed" flag for Z (set when LIMIT_Z reached during HOME).
static volatile bool z_homed = false;

static int32_t z_max_mm = 200;

// Bounce distance after LIMIT_Z hit during HOME
static uint32_t z_jmp_mm = 0;

typedef enum {
  Z_HOME_NONE = 0,
  Z_HOME_TO_SWITCH,
  Z_HOME_BOUNCE,
} z_home_phase_t;

static volatile z_home_phase_t z_home_phase = Z_HOME_NONE;

// Motion settings in PHYSICAL units (persisted in NVM)
static uint32_t spd_z_mm_s = 50, acl_z_mm_s2 = 250;
static uint32_t spd_x_deg_s = 300, acl_x_deg_s2 = 1000;

// Keep TIM3 base running permanently. We only enable/disable CC interrupts per channel.
// This avoids a HAL edge-case where stopping one OC channel can disable the timer and
// prevent the other channel from generating CC interrupts until reset.
static inline void tim3_enable_channel_it(uint32_t ch) {
  if (ch == TIM_CHANNEL_1) {
    __HAL_TIM_CLEAR_IT(&htim3, TIM_IT_CC1);
    __HAL_TIM_ENABLE_IT(&htim3, TIM_IT_CC1);
    TIM_CCxChannelCmd(htim3.Instance, TIM_CHANNEL_1, TIM_CCx_ENABLE);
  } else if (ch == TIM_CHANNEL_2) {
    __HAL_TIM_CLEAR_IT(&htim3, TIM_IT_CC2);
    __HAL_TIM_ENABLE_IT(&htim3, TIM_IT_CC2);
    TIM_CCxChannelCmd(htim3.Instance, TIM_CHANNEL_2, TIM_CCx_ENABLE);
  }
  __HAL_TIM_ENABLE(&htim3);
}

static inline void tim3_disable_channel_it(uint32_t ch) {
  if (ch == TIM_CHANNEL_1) {
    __HAL_TIM_DISABLE_IT(&htim3, TIM_IT_CC1);
    TIM_CCxChannelCmd(htim3.Instance, TIM_CHANNEL_1, TIM_CCx_DISABLE);
    __HAL_TIM_CLEAR_IT(&htim3, TIM_IT_CC1);
  } else if (ch == TIM_CHANNEL_2) {
    __HAL_TIM_DISABLE_IT(&htim3, TIM_IT_CC2);
    TIM_CCxChannelCmd(htim3.Instance, TIM_CHANNEL_2, TIM_CCx_DISABLE);
    __HAL_TIM_CLEAR_IT(&htim3, TIM_IT_CC2);
  }
}

static inline bool limit_z_active(void) {
  // LIMIT_Z configured with pull-up; treat active when pin reads low.
  return (HAL_GPIO_ReadPin(LIMIT_Z_GPIO_Port, LIMIT_Z_Pin) == GPIO_PIN_RESET);
}

static uint32_t get_tim3_clk_hz(void) {
  // TIM3 is on APB1.
  uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();
  // If APB1 prescaler != 1, timer clock = 2*PCLK1
  uint32_t ppre = (RCC->CFGR >> RCC_CFGR_PPRE1_Pos) & 0x7u;
  if (ppre >= 4u) return pclk1 * 2u;
  return pclk1;
}

static int32_t z_mm_to_steps(int32_t mm) {
  // steps = mm * (z_steps_per_mm_x1000/1000) with rounding
  int64_t num = (int64_t)mm * (int64_t)z_steps_per_mm_x1000;
  if (num >= 0) num += 500;
  else num -= 500;
  return (int32_t)(num / 1000);
}

static int32_t z_steps_to_mm(int32_t steps) {
  // mm = steps / steps_per_mm
  if (z_steps_per_mm_x1000 == 0) return 0;
  int64_t num = (int64_t)steps * 1000;
  if (num >= 0) num += (int64_t)z_steps_per_mm_x1000 / 2;
  else num -= (int64_t)z_steps_per_mm_x1000 / 2;
  return (int32_t)(num / (int64_t)z_steps_per_mm_x1000);
}

static int32_t x_deg_to_steps(int32_t deg) {
  // steps = deg * (x_steps_per_deg_x1000/1000) with rounding
  int64_t num = (int64_t)deg * (int64_t)x_steps_per_deg_x1000;
  if (num >= 0) num += 500;
  else num -= 500;
  return (int32_t)(num / 1000);
}

static int32_t x_steps_to_deg(int32_t steps) {
  if (x_steps_per_deg_x1000 == 0) return 0;
  int64_t num = (int64_t)steps * 1000;
  if (num >= 0) num += (int64_t)x_steps_per_deg_x1000 / 2;
  else num -= (int64_t)x_steps_per_deg_x1000 / 2;
  return (int32_t)(num / (int64_t)x_steps_per_deg_x1000);
}

static void axis_stop(axis_state_t *a) {
  a->active = false;
  a->homing = false;
  a->v = 0.0f;
  a->remaining = 0;
}

static void axis_start(axis_state_t *a, app_axis_t axis, int32_t target_steps, float vmax, float accel) {
  a->target_steps = target_steps;
  int32_t delta = target_steps - a->pos_steps;
  if (delta == 0) {
    axis_stop(a);
    return;
  }
  a->dir = (delta > 0) ? +1 : -1;
  a->remaining = (uint32_t)llabs((long long)delta);
  a->v = 0.0f;
  a->vmax = fmaxf(1.0f, vmax);
  a->a = fmaxf(1.0f, accel);
  a->toggle_state = false;

  if (axis == AXIS_Z) {
    HAL_GPIO_WritePin(DIR_Z_GPIO_Port, DIR_Z_Pin, ((a->dir > 0) ^ (dir_z_invert != 0)) ? GPIO_PIN_SET : GPIO_PIN_RESET);
  } else {
    HAL_GPIO_WritePin(DIR_X_GPIO_Port, DIR_X_Pin, ((a->dir > 0) ^ (dir_x_invert != 0)) ? GPIO_PIN_SET : GPIO_PIN_RESET);
  }

  // schedule first toggle soon
  uint32_t cnt = __HAL_TIM_GET_COUNTER(&htim3);
  uint32_t interval = tim3_clk_hz / 2000u; // ~0.5ms initial half-period
  if (interval < 200u) interval = 200u;
  a->next_ccr = cnt + interval;
  if (axis == AXIS_Z) {
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, a->next_ccr);
  } else {
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, a->next_ccr);
  }

  // Ensure timer/channel is running
  tim3_enable_channel_it((axis == AXIS_Z) ? TIM_CHANNEL_1 : TIM_CHANNEL_2);

  a->active = true;
}

void app_motion_init(const app_config_t *cfg) {
  tim3_clk_hz = get_tim3_clk_hz();

  // Start TIM3 base once; we manage CC interrupts ourselves.
  (void)HAL_TIM_Base_Start(&htim3);

  z.pos_steps = 0;
  x.pos_steps = 0;
  axis_stop(&z);
  axis_stop(&x);
  tim3_disable_channel_it(TIM_CHANNEL_1);
  tim3_disable_channel_it(TIM_CHANNEL_2);
  z_homed = false;
  z_home_phase = Z_HOME_NONE;

  if (cfg) {
    z_max_mm = cfg->z_max_mm;

    // Calibration
    z_steps_per_mm_x1000 = (cfg->z_steps_per_mm_x1000 == 0) ? 80000u : cfg->z_steps_per_mm_x1000;
    x_steps_per_deg_x1000 = (cfg->x_steps_per_deg_x1000 == 0) ? 4444u : cfg->x_steps_per_deg_x1000;
    dir_z_invert = cfg->dir_z_invert;
    dir_x_invert = cfg->dir_x_invert;

    // Speeds (physical units)
    spd_z_mm_s = cfg->spd_z_mm_s;
    acl_z_mm_s2 = cfg->acl_z_mm_s2;
    spd_x_deg_s = cfg->spd_x_deg_s;
    acl_x_deg_s2 = cfg->acl_x_deg_s2;

    // Homing bounce
    z_jmp_mm = cfg->z_jmp_mm;
  }
}

bool app_motion_is_busy(void) { return z.active || x.active; }

int32_t app_motion_get_z_mm(void) { return z_steps_to_mm(z.pos_steps); }
int32_t app_motion_get_x_deg(void) { return x_steps_to_deg(x.pos_steps); }

int32_t app_motion_get_z_steps(void) { return z.pos_steps; }
int32_t app_motion_get_x_steps(void) { return x.pos_steps; }

int32_t app_motion_get_z_target_steps(void) { return z.target_steps; }
int32_t app_motion_get_x_target_steps(void) { return x.target_steps; }
int32_t app_motion_get_z_target_mm(void) { return z_steps_to_mm(z.target_steps); }
int32_t app_motion_get_x_target_deg(void) { return x_steps_to_deg(x.target_steps); }

bool app_motion_get_limit_z(void) { return limit_z_active(); }
bool app_motion_get_z_homed(void) { return z_homed; }

// Calibration getters
uint32_t app_motion_get_z_steps_per_mm_x1000(void) { return z_steps_per_mm_x1000; }
uint32_t app_motion_get_x_steps_per_deg_x1000(void) { return x_steps_per_deg_x1000; }
uint8_t app_motion_get_dir_z_invert(void) { return dir_z_invert; }
uint8_t app_motion_get_dir_x_invert(void) { return dir_x_invert; }

// Calibration setters (applied immediately)
void app_motion_set_z_steps_per_mm_x1000(uint32_t v) { if (v > 0) z_steps_per_mm_x1000 = v; }
void app_motion_set_x_steps_per_deg_x1000(uint32_t v) { if (v > 0) x_steps_per_deg_x1000 = v; }
void app_motion_set_dir_z_invert(uint8_t inv) { dir_z_invert = inv ? 1 : 0; }
void app_motion_set_dir_x_invert(uint8_t inv) { dir_x_invert = inv ? 1 : 0; }

void app_motion_set_z_zero(void) { z.pos_steps = 0; }
void app_motion_set_x_zero(void) { x.pos_steps = 0; }

void app_motion_set_z_max_mm(int32_t max_mm) {
  if (max_mm < 0) max_mm = 0;
  z_max_mm = max_mm;
}
int32_t app_motion_get_z_max_mm(void) { return z_max_mm; }

void app_motion_set_z_jmp_mm(uint32_t mm) { z_jmp_mm = mm; }
uint32_t app_motion_get_z_jmp_mm(void) { return z_jmp_mm; }

// Physical speed/accel setters
void app_motion_set_spd_z_mm_s(uint32_t v) { spd_z_mm_s = (v < 1u) ? 1u : v; }
void app_motion_set_acl_z_mm_s2(uint32_t a) { acl_z_mm_s2 = (a < 1u) ? 1u : a; }
void app_motion_set_spd_x_deg_s(uint32_t v) { spd_x_deg_s = (v < 1u) ? 1u : v; }
void app_motion_set_acl_x_deg_s2(uint32_t a) { acl_x_deg_s2 = (a < 1u) ? 1u : a; }

uint32_t app_motion_get_spd_z_mm_s(void) { return spd_z_mm_s; }
uint32_t app_motion_get_acl_z_mm_s2(void) { return acl_z_mm_s2; }
uint32_t app_motion_get_spd_x_deg_s(void) { return spd_x_deg_s; }
uint32_t app_motion_get_acl_x_deg_s2(void) { return acl_x_deg_s2; }

// Derived steps/s (for status/debug)
static uint32_t z_steps_per_s_from_mm_s(uint32_t mm_s) {
  uint64_t num = (uint64_t)mm_s * (uint64_t)z_steps_per_mm_x1000;
  return (uint32_t)((num + 500u) / 1000u);
}
static uint32_t z_steps_per_s2_from_mm_s2(uint32_t mm_s2) {
  uint64_t num = (uint64_t)mm_s2 * (uint64_t)z_steps_per_mm_x1000;
  return (uint32_t)((num + 500u) / 1000u);
}
static uint32_t x_steps_per_s_from_deg_s(uint32_t deg_s) {
  uint64_t num = (uint64_t)deg_s * (uint64_t)x_steps_per_deg_x1000;
  return (uint32_t)((num + 500u) / 1000u);
}
static uint32_t x_steps_per_s2_from_deg_s2(uint32_t deg_s2) {
  uint64_t num = (uint64_t)deg_s2 * (uint64_t)x_steps_per_deg_x1000;
  return (uint32_t)((num + 500u) / 1000u);
}

uint32_t app_motion_get_spd_z_steps_s(void) { return z_steps_per_s_from_mm_s(spd_z_mm_s); }
uint32_t app_motion_get_acl_z_steps_s2(void) { return z_steps_per_s2_from_mm_s2(acl_z_mm_s2); }
uint32_t app_motion_get_spd_x_steps_s(void) { return x_steps_per_s_from_deg_s(spd_x_deg_s); }
uint32_t app_motion_get_acl_x_steps_s2(void) { return x_steps_per_s2_from_deg_s2(acl_x_deg_s2); }

app_motion_status_t app_motion_move_z_abs_mm(int32_t z_mm) {
  if (z.active) return MOT_BUSY;
  if (z_mm < 0) z_mm = 0;
  if (z_mm > z_max_mm) return MOT_ERR_LIMIT;
  axis_start(&z, AXIS_Z, z_mm_to_steps(z_mm), (float)app_motion_get_spd_z_steps_s(), (float)app_motion_get_acl_z_steps_s2());
  return MOT_OK;
}

app_motion_status_t app_motion_move_z_rel_mm(int32_t dz_mm) {
  int32_t target = app_motion_get_z_mm() + dz_mm;
  return app_motion_move_z_abs_mm(target);
}

app_motion_status_t app_motion_move_x_abs_deg(int32_t x_deg) {
  if (x.active) return MOT_BUSY;

  // Unlimited rotation: interpret command as an angle in [0..360) and move via the shortest path.
  // We keep internal X position wrapped to one revolution.
  int32_t tgt = x_deg % 360;
  if (tgt < 0) tgt += 360;
  int32_t cur = app_motion_get_x_deg();
  int32_t delta = ((tgt - cur + 540) % 360) - 180; // [-180..179]
  if (delta == -180) delta = 180;                 // tie-break

  axis_start(&x, AXIS_X, x.pos_steps + x_deg_to_steps(delta), (float)app_motion_get_spd_x_steps_s(),
      (float)app_motion_get_acl_x_steps_s2());
  return MOT_OK;
}

app_motion_status_t app_motion_move_x_rel_deg(int32_t dx_deg) {
  int32_t target = app_motion_get_x_deg() + dx_deg;
  return app_motion_move_x_abs_deg(target);
}

app_motion_status_t app_motion_home(void) {
  if (app_motion_is_busy()) return MOT_BUSY;

  // X axis: just zero
  x.pos_steps = 0;

  // Z axis: move towards negative direction until LIMIT_Z becomes active
  z.homing = true;
  z_home_phase = Z_HOME_TO_SWITCH;
  z.max_steps_guard = (uint32_t)(z_mm_to_steps(z_max_mm) + z_mm_to_steps(50));

  // If already at switch, set zero and perform bounce (if configured)
  if (limit_z_active()) {
    z.pos_steps = 0;
    z_homed = false;
    if (z_jmp_mm > 0) {
      z_home_phase = Z_HOME_BOUNCE;
      axis_start(&z, AXIS_Z, z_mm_to_steps((int32_t)z_jmp_mm), (float)(app_motion_get_spd_z_steps_s() / 6u),
          (float)(app_motion_get_acl_z_steps_s2() / 6u));
    } else {
      z.homing = false;
      z_home_phase = Z_HOME_NONE;
      z_homed = true;
    }
    return MOT_OK;
  }

  // Start motion to a negative target far away (guarded)
  axis_start(&z, AXIS_Z, z.pos_steps - (int32_t)z.max_steps_guard, (float)(app_motion_get_spd_z_steps_s() / 4u),
      (float)(app_motion_get_acl_z_steps_s2() / 4u));
  return MOT_OK;
}

static void axis_step_update(axis_state_t *a) {
  if (!a->active) return;

  // On rising edge: count step
  a->pos_steps += a->dir;

  // Keep X within a single revolution (0..360) so absolute moves can choose shortest path.
  if (a == &x) {
    int32_t rev = x_deg_to_steps(360);
    if (rev > 0) {
      int32_t m = a->pos_steps % rev;
      if (m < 0) m += rev;
      a->pos_steps = m;
    }
  }
  if (a->remaining > 0) a->remaining--;

  // Homing stop condition
  if (a->homing) {
    if (z_home_phase == Z_HOME_TO_SWITCH && limit_z_active()) {
      a->pos_steps = 0;
      // Bounce away if requested
      if (z_jmp_mm > 0) {
        z_home_phase = Z_HOME_BOUNCE;
        axis_start(&z, AXIS_Z, z_mm_to_steps((int32_t)z_jmp_mm), (float)(app_motion_get_spd_z_steps_s() / 6u),
            (float)(app_motion_get_acl_z_steps_s2() / 6u));
        return;
      }

      z_homed = true;
      z_home_phase = Z_HOME_NONE;
      axis_stop(a);
      tim3_disable_channel_it(TIM_CHANNEL_1);
      return;
    }
    if (z_home_phase == Z_HOME_TO_SWITCH) {
      if (a->max_steps_guard > 0) a->max_steps_guard--; else {
        // fail-safe
        axis_stop(a);
        tim3_disable_channel_it(TIM_CHANNEL_1);
        z_home_phase = Z_HOME_NONE;
        return;
      }
    }
  }

  if (a->remaining == 0) {
    if (a->homing && z_home_phase == Z_HOME_BOUNCE) {
      z_homed = true;
      z_home_phase = Z_HOME_NONE;
      a->homing = false;
    }
    axis_stop(a);
    return;
  }

  // Trapezoidal profile decision
  float v = a->v;
  if (v < 1.0f) v = 1.0f;

  // stopping distance in steps
  float stop_dist = (v * v) / (2.0f * a->a);
  if (stop_dist >= (float)a->remaining) {
    // decelerate
    v -= a->a / v; // approx per-step decel (dt = 1/v)
    if (v < 1.0f) v = 1.0f;
  } else {
    // accelerate up to vmax
    v += a->a / v;
    if (v > a->vmax) v = a->vmax;
  }
  a->v = v;
}

static uint32_t axis_half_period_ticks(const axis_state_t *a) {
  float v = a->v;
  if (v < 1.0f) v = 1.0f;
  float half_period_s = 0.5f / v;
  uint32_t ticks = (uint32_t)(half_period_s * (float)tim3_clk_hz);
  if (ticks < 200u) ticks = 200u; // limit max freq
  if (ticks > 0xFFFFu) ticks = 0xFFFFu;
  return ticks;
}

void app_motion_on_tim_oc(uint32_t tim_channel) {
  axis_state_t *a = NULL;
  uint32_t ch = 0;

  if (tim_channel == HAL_TIM_ACTIVE_CHANNEL_1) {
    a = &z;
    ch = TIM_CHANNEL_1;
  } else if (tim_channel == HAL_TIM_ACTIVE_CHANNEL_2) {
    a = &x;
    ch = TIM_CHANNEL_2;
  } else {
    return;
  }

  if (!a->active) {
    tim3_disable_channel_it(ch);
    return;
  }

  // software edge tracking (hardware toggles pin)
  a->toggle_state = !a->toggle_state;
  if (a->toggle_state) {
    axis_step_update(a);
    if (!a->active) {
      tim3_disable_channel_it(ch);
      return;
    }
  }

  // schedule next toggle
  uint32_t interval = axis_half_period_ticks(a);
  a->next_ccr += interval;
  __HAL_TIM_SET_COMPARE(&htim3, ch, a->next_ccr);
}

void app_motion_stop_z(void) {
  axis_stop(&z);
  tim3_disable_channel_it(TIM_CHANNEL_1);
}

void app_motion_stop_x(void) {
  axis_stop(&x);
  tim3_disable_channel_it(TIM_CHANNEL_2);
}

void app_motion_stop_all(void) {
  app_motion_stop_z();
  app_motion_stop_x();
}
