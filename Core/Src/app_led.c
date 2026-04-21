#include "app_led.h"

#include "tim.h"

static volatile bool g_led_enabled = false;
static volatile app_led_levels_t g_levels = {0};

typedef struct {
  bool active;
  uint32_t end_tick;
  bool prev_enabled;
} pulse_state_t;

static pulse_state_t pulse = {0};

static void apply_pwm(void) {
  // TIM1: W=CH1 (PA8), UV=CH3 (PA10)
  // TIM2: R=CH1 (PA5), G=CH3 (PA2), B=CH4 (PA3)
  uint32_t r = g_led_enabled ? g_levels.r : 0;
  uint32_t g = g_led_enabled ? g_levels.g : 0;
  uint32_t b = g_led_enabled ? g_levels.b : 0;
  uint32_t w = g_led_enabled ? g_levels.w : 0;
  uint32_t uv = g_led_enabled ? g_levels.uv : 0;

  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, r);
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, g);
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, b);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, w);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, uv);
}

void app_led_init(const app_led_levels_t *levels, bool enabled) {
  if (levels) g_levels = *levels;
  g_led_enabled = enabled;

  // Start PWM outputs
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4);

  apply_pwm();
}

void app_led_set_enabled(bool on) {
  g_led_enabled = on;
  apply_pwm();
}

bool app_led_get_enabled(void) { return g_led_enabled; }

static void set_level(uint8_t *dst, uint8_t pwm) {
  *dst = pwm;
  apply_pwm();
}

void app_led_set_level_r(uint8_t pwm) { set_level((uint8_t *)&g_levels.r, pwm); }
void app_led_set_level_g(uint8_t pwm) { set_level((uint8_t *)&g_levels.g, pwm); }
void app_led_set_level_b(uint8_t pwm) { set_level((uint8_t *)&g_levels.b, pwm); }
void app_led_set_level_w(uint8_t pwm) { set_level((uint8_t *)&g_levels.w, pwm); }
void app_led_set_level_uv(uint8_t pwm) { set_level((uint8_t *)&g_levels.uv, pwm); }

app_led_levels_t app_led_get_levels(void) { return g_levels; }

void app_led_pulse(uint32_t duration_ms) {
  // pulse = enable LEDs for given duration, then restore previous enabled state.
  pulse.active = true;
  pulse.prev_enabled = g_led_enabled;
  g_led_enabled = true;
  apply_pwm();
  pulse.end_tick = HAL_GetTick() + duration_ms;
}

void app_led_task(void) {
  if (pulse.active) {
    // handle tick overflow safely
    if ((int32_t)(HAL_GetTick() - pulse.end_tick) >= 0) {
      pulse.active = false;
      g_led_enabled = pulse.prev_enabled;
      apply_pwm();
    }
  }
}
