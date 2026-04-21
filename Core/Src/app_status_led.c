#include "app_status_led.h"

#include "main.h"
#include "gpio.h"
#include "stm32f4xx_hal.h"

static bool g_err = false;

void app_status_led_init(void) {
  // Default OFF
  HAL_GPIO_WritePin(STATUS_LED_GPIO_Port, STATUS_LED_Pin, GPIO_PIN_RESET);
  g_err = false;
}

void app_status_led_set_error(bool on) { g_err = on; }

static void led_on(bool on) {
  HAL_GPIO_WritePin(STATUS_LED_GPIO_Port, STATUS_LED_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void app_status_led_task(bool busy) {
  uint32_t t = HAL_GetTick();

  if (g_err) {
    // double blink every 1s:
    // ON 80ms, OFF 120ms, ON 80ms, OFF rest
    uint32_t m = t % 1000u;
    bool on = (m < 80u) || (m >= 200u && m < 280u);
    led_on(on);
    return;
  }

  if (busy) {
    // fast blink 5Hz (100ms ON / 100ms OFF)
    led_on(((t / 100u) & 1u) != 0u);
  } else {
    // idle slow blink 1Hz (200ms ON / 800ms OFF)
    uint32_t m = t % 1000u;
    led_on(m < 200u);
  }
}
