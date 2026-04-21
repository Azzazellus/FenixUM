#include "app_cmd.h"

#include <ctype.h>
#include <stdbool.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "app_led.h"
#include "app_motion.h"
#include "app_nvm.h"
#include "app_status_led.h"
#include "usbd_cdc_if.h"

#include "stm32f4xx_hal.h"

// --- simple RX ring buffer ---
#define RX_RING_SIZE 512
static volatile uint8_t rx_ring[RX_RING_SIZE];
static volatile uint16_t rx_w = 0;
static volatile uint16_t rx_r = 0;

static app_config_t *g_cfg = NULL;

static void tx_str(const char *s) {
  if (!s) return;
  // CDC_Transmit_FS is non-blocking and may return USBD_BUSY.
  // For short command responses we use a small retry loop so replies don't get lost.
  uint16_t len = (uint16_t)strlen(s);
  for (uint32_t i = 0; i < 50; i++) {
    if (CDC_Transmit_FS((uint8_t *)s, len) == USBD_OK) return;
    HAL_Delay(1);
  }
}

static void txf(const char *fmt, ...) {
  char buf[160];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  if (n > 0) {
    if (n >= (int)sizeof(buf)) n = (int)sizeof(buf) - 1;
    for (uint32_t i = 0; i < 50; i++) {
      if (CDC_Transmit_FS((uint8_t *)buf, (uint16_t)n) == USBD_OK) break;
      HAL_Delay(1);
    }
  }
}

static uint8_t percent_to_pwm(int32_t pct) {
  if (pct < 0) pct = 0;
  if (pct > 100) pct = 100;
  // map 0..100 to 0..255
  return (uint8_t)((pct * 255 + 50) / 100);
}

static void send_help(void) {
  tx_str(
      "ERR:unknown command. Available commands:\r\n"
      "R_xx | G_xx | B_xx | W_xx | UV_xx  (brightness 0-100%)\r\n"
      "LED_ON | LED_OFF | PLS_xxx (pulse ms)\r\n"
      "Z_xxxx (abs mm) | ZZ_(+/-)xxxx (rel mm) | SZZ (zero Z)\r\n"
      "X_xxx (abs deg) | XX_(+/-)xxx (rel deg) | SZX (zero X)\r\n"
      "SPDZ_xxx | ACLZ_xxx  (Z speed mm/s, accel mm/s^2)\r\n"
      "SPDX_xxx | ACLX_xxx  (X speed deg/s, accel deg/s^2)\r\n"
      "JMP_xx (Z bounce after HOME, mm)\r\n"
      "CALZ_xxxxx (Z steps/mm *1000) | CALX_xxxxx (X steps/deg *1000)\r\n"
      "DIRZ_0/1 | DIRX_0/1 | GETCAL\r\n"
      "HOME | POS | STATUS | STOP | CLEAR | REBOOT\r\n"
      "SMLZ_xxxx (set Z max limit mm)\r\n");
}

static void save_cfg(void) {
  if (!g_cfg) return;
  // keep current LED levels in config
  g_cfg->led = app_led_get_levels();
  g_cfg->led_enabled_default = 0; // do nothing at boot
  g_cfg->z_max_mm = app_motion_get_z_max_mm();
  g_cfg->z_steps_per_mm_x1000 = app_motion_get_z_steps_per_mm_x1000();
  g_cfg->x_steps_per_deg_x1000 = app_motion_get_x_steps_per_deg_x1000();
  g_cfg->dir_z_invert = app_motion_get_dir_z_invert();
  g_cfg->dir_x_invert = app_motion_get_dir_x_invert();
  g_cfg->spd_z_mm_s = app_motion_get_spd_z_mm_s();
  g_cfg->acl_z_mm_s2 = app_motion_get_acl_z_mm_s2();
  g_cfg->spd_x_deg_s = app_motion_get_spd_x_deg_s();
  g_cfg->acl_x_deg_s2 = app_motion_get_acl_x_deg_s2();
  g_cfg->z_jmp_mm = app_motion_get_z_jmp_mm();
  (void)app_nvm_save(g_cfg);
}

static void handle_status(void) {
  txf("STATUS\r\n");
  txf("BUSY=%d\r\n", app_motion_is_busy() ? 1 : 0);
  // Axis Z details
  txf("Z_MM=%ld\r\n", (long)app_motion_get_z_mm());
  txf("Z_STEPS=%ld\r\n", (long)app_motion_get_z_steps());
  txf("Z_TGT_MM=%ld\r\n", (long)app_motion_get_z_target_mm());
  txf("Z_TGT_STEPS=%ld\r\n", (long)app_motion_get_z_target_steps());
  txf("Z_HOME=%d LIMIT_Z=%d\r\n", app_motion_get_z_homed() ? 1 : 0, app_motion_get_limit_z() ? 1 : 0);
  txf("Z_MAX_MM=%ld\r\n", (long)app_motion_get_z_max_mm());
  txf("Z_JMP_MM=%lu\r\n", (unsigned long)app_motion_get_z_jmp_mm());
  txf("Z_STPMM_X1000=%lu\r\n", (unsigned long)app_motion_get_z_steps_per_mm_x1000());
  txf("SPDZ_MM_S=%lu ACLZ_MM_S2=%lu\r\n", (unsigned long)app_motion_get_spd_z_mm_s(),
      (unsigned long)app_motion_get_acl_z_mm_s2());
  txf("SPDZ_STEPS_S=%lu ACLZ_STEPS_S2=%lu\r\n", (unsigned long)app_motion_get_spd_z_steps_s(),
      (unsigned long)app_motion_get_acl_z_steps_s2());
  txf("DIRZ_INV=%u\r\n", (unsigned)app_motion_get_dir_z_invert());

  // Axis X details
  txf("X_DEG=%ld\r\n", (long)app_motion_get_x_deg());
  txf("X_STEPS=%ld\r\n", (long)app_motion_get_x_steps());
  txf("X_TGT_DEG=%ld\r\n", (long)app_motion_get_x_target_deg());
  txf("X_TGT_STEPS=%ld\r\n", (long)app_motion_get_x_target_steps());
  txf("X_STPDEG_X1000=%lu\r\n", (unsigned long)app_motion_get_x_steps_per_deg_x1000());
  txf("SPDX_DEG_S=%lu ACLX_DEG_S2=%lu\r\n", (unsigned long)app_motion_get_spd_x_deg_s(),
      (unsigned long)app_motion_get_acl_x_deg_s2());
  txf("SPDX_STEPS_S=%lu ACLX_STEPS_S2=%lu\r\n", (unsigned long)app_motion_get_spd_x_steps_s(),
      (unsigned long)app_motion_get_acl_x_steps_s2());
  txf("DIRX_INV=%u\r\n", (unsigned)app_motion_get_dir_x_invert());
  app_led_levels_t lv = app_led_get_levels();
  txf("LED_EN=%d R=%u G=%u B=%u W=%u UV=%u\r\n", app_led_get_enabled() ? 1 : 0, lv.r, lv.g, lv.b, lv.w, lv.uv);
}

static void handle_pos(void) {
  txf("POS Z=%ldmm X=%lddeg\r\n", (long)app_motion_get_z_mm(), (long)app_motion_get_x_deg());
}

static bool starts_with(const char *s, const char *pfx) {
  return strncmp(s, pfx, strlen(pfx)) == 0;
}
static bool starts_with_ci(const char *p, const char *pref) {
  while (*pref) {
    if (!*p) return false;
    if (tolower((unsigned char)*p) != tolower((unsigned char)*pref)) return false;
    p++;
    pref++;
  }
  return true;
}

static bool parse_i32(const char *s, int32_t *out, int *consumed) {
  int i = 0;
  bool neg = false;
  int32_t v = 0;

  if (s[i] == '-') {
    neg = true;
    i++;
  }
  if (!isdigit((unsigned char)s[i])) return false;

  while (isdigit((unsigned char)s[i])) {
    v = (v * 10) + (int32_t)(s[i] - '0');
    i++;
  }

  *out = neg ? -v : v;
  if (consumed) *consumed = i;
  return true;
}

static void trim_line(char *s) {
  // trim spaces and CR/LF
  size_t n = strlen(s);
  while (n && (s[n - 1] == '\r' || s[n - 1] == '\n' || isspace((unsigned char)s[n - 1]))) {
    s[n - 1] = 0;
    n--;
  }
  // left trim
  char *p = s;
  while (*p && isspace((unsigned char)*p)) p++;
  if (p != s) memmove(s, p, strlen(p) + 1);
}

static bool parse_int_after_underscore(const char *s, int32_t *out) {
  const char *u = strchr(s, '_');
  if (!u) return false;
  char *end = NULL;
  long v = strtol(u + 1, &end, 10);
  if (end == u + 1) return false;
  *out = (int32_t)v;
  return true;
}

static void process_line(char *line) {
  trim_line(line);
  if (line[0] == 0) return;

  // Brightness commands: allow multiple occurrences anywhere in the line
  // Examples: "R_10 G_20", "set: uv_5; r_80", "g_10 r_5 b_0 w_100"
  {
    bool any_applied = false;

    for (char *p = line; *p; p++) {

      // UV_
      if (starts_with_ci(p, "uv_")) {
        int32_t pct = 0;
        int n = 0;
        if (!parse_i32(p + 3, &pct, &n)) {  // after "uv_"
          send_help();
          return;
        }
        app_led_set_level_uv(percent_to_pwm(pct));
        any_applied = true;

        // skip "uv_" + number (n chars). p points at 'u' now.
        p += 2 + n;
        continue;
      }

      // R_/G_/B_/W_
      char c0 = (char)tolower((unsigned char)p[0]);
      if ((c0 == 'r' || c0 == 'g' || c0 == 'b' || c0 == 'w') && p[1] == '_') {
        int32_t pct = 0;
        int n = 0;
        if (!parse_i32(p + 2, &pct, &n)) {  // after "x_"
          send_help();
          return;
        }

        uint8_t pwm = percent_to_pwm(pct);
        switch (c0) {
        case 'r': app_led_set_level_r(pwm); break;
        case 'g': app_led_set_level_g(pwm); break;
        case 'b': app_led_set_level_b(pwm); break;
        case 'w': app_led_set_level_w(pwm); break;
        default: break;
        }
        any_applied = true;

        // skip "x_" + number (n chars). p points at x now.
        p += 1 + n;
        continue;
      }
    }

    if (any_applied) {
      save_cfg();
      tx_str("OK\r\n");
      return;
    }
  }


  if (strcmp(line, "LED_ON") == 0) {
    app_led_set_enabled(true);
    tx_str("OK\r\n");
    return;
  }
  if (strcmp(line, "LED_OFF") == 0) {
    app_led_set_enabled(false);
    tx_str("OK\r\n");
    return;
  }
  if (starts_with(line, "PLS_") ) {
    int32_t ms = 0;
    if (!parse_int_after_underscore(line, &ms) || ms < 0) {
      send_help();
      return;
    }
    app_led_pulse((uint32_t)ms);
    tx_str("OK\r\n");
    return;
  }

  if (strcmp(line, "POS") == 0) {
    handle_pos();
    return;
  }
  if (strcmp(line, "STATUS") == 0) {
    handle_status();
    return;
  }

  if (strcmp(line, "GETCAL") == 0) {
    txf("CAL\r\n");
    txf("CALZ_STPMM_X1000=%lu\r\n", (unsigned long)app_motion_get_z_steps_per_mm_x1000());
    txf("CALX_STPDEG_X1000=%lu\r\n", (unsigned long)app_motion_get_x_steps_per_deg_x1000());
    txf("DIRZ_INV=%u DIRX_INV=%u\r\n", (unsigned)app_motion_get_dir_z_invert(), (unsigned)app_motion_get_dir_x_invert());
    return;
  }

  if (strcmp(line, "STOP") == 0) {
    app_motion_stop_all();
    tx_str("OK\r\n");
    return;
  }

  if (strcmp(line, "SZX") == 0) {
    app_motion_set_x_zero();
    tx_str("OK\r\n");
    return;
  }
  if (strcmp(line, "SZZ") == 0) {
    app_motion_set_z_zero();
    tx_str("OK\r\n");
    return;
  }

  if (strcmp(line, "HOME") == 0) {
    app_motion_status_t st = app_motion_home();
    if (st == MOT_OK) {
      tx_str("OK\r\n");
    } else {
      app_status_led_set_error(true);
      tx_str("ERR:BUSY\r\n");
    }
    return;
  }

  if (strcmp(line, "CLEAR") == 0) {
    // placeholder: for now only acknowledges
    app_status_led_set_error(false);
    tx_str("OK\r\n");
    return;
  }

  if (starts_with(line, "CALZ_")) {
    int32_t v = 0;
    if (!parse_int_after_underscore(line, &v) || v <= 0) { send_help(); return; }
    app_motion_set_z_steps_per_mm_x1000((uint32_t)v);
    save_cfg();
    tx_str("OK\r\n");
    return;
  }
  if (starts_with(line, "CALX_")) {
    int32_t v = 0;
    if (!parse_int_after_underscore(line, &v) || v <= 0) { send_help(); return; }
    app_motion_set_x_steps_per_deg_x1000((uint32_t)v);
    save_cfg();
    tx_str("OK\r\n");
    return;
  }
  if (starts_with(line, "DIRZ_")) {
    int32_t v = 0;
    if (!parse_int_after_underscore(line, &v) || (v != 0 && v != 1)) { send_help(); return; }
    app_motion_set_dir_z_invert((uint8_t)v);
    save_cfg();
    tx_str("OK\r\n");
    return;
  }
  if (starts_with(line, "DIRX_")) {
    int32_t v = 0;
    if (!parse_int_after_underscore(line, &v) || (v != 0 && v != 1)) { send_help(); return; }
    app_motion_set_dir_x_invert((uint8_t)v);
    save_cfg();
    tx_str("OK\r\n");
    return;
  }

  if (strcmp(line, "REBOOT") == 0) {
    tx_str("OK\r\n");
    HAL_Delay(10);
    NVIC_SystemReset();
    return;
  }

  // Motion: Z and X absolute
  if (starts_with(line, "Z_") && !starts_with(line, "ZZ_")) {
    int32_t mm = 0;
    if (!parse_int_after_underscore(line, &mm)) { send_help(); return; }
    app_motion_status_t st = app_motion_move_z_abs_mm(mm);
    if (st == MOT_OK) {
      tx_str("OK\r\n");
    } else {
      app_status_led_set_error(true);
      if (st == MOT_BUSY) tx_str("ERR:BUSY\r\n");
      else if (st == MOT_ERR_LIMIT) tx_str("ERR:LIMIT\r\n");
      else tx_str("ERR\r\n");
    }
    return;
  }
  if (starts_with(line, "X_") && !starts_with(line, "XX_")) {
    int32_t deg = 0;
    if (!parse_int_after_underscore(line, &deg)) { send_help(); return; }
    app_motion_status_t st = app_motion_move_x_abs_deg(deg);
    if (st == MOT_OK) {
      tx_str("OK\r\n");
    } else {
      app_status_led_set_error(true);
      tx_str("ERR:BUSY\r\n");
    }
    return;
  }

  // Motion relative
  if (starts_with(line, "ZZ_") ) {
    int32_t dmm = 0;
    if (!parse_int_after_underscore(line, &dmm)) { send_help(); return; }
    app_motion_status_t st = app_motion_move_z_rel_mm(dmm);
    if (st == MOT_OK) {
      tx_str("OK\r\n");
    } else {
      app_status_led_set_error(true);
      if (st == MOT_BUSY) tx_str("ERR:BUSY\r\n");
      else if (st == MOT_ERR_LIMIT) tx_str("ERR:LIMIT\r\n");
      else tx_str("ERR\r\n");
    }
    return;
  }
  if (starts_with(line, "XX_") ) {
    int32_t ddeg = 0;
    if (!parse_int_after_underscore(line, &ddeg)) { send_help(); return; }
    app_motion_status_t st = app_motion_move_x_rel_deg(ddeg);
    if (st == MOT_OK) {
      tx_str("OK\r\n");
    } else {
      app_status_led_set_error(true);
      tx_str("ERR:BUSY\r\n");
    }
    return;
  }

  // Speed/Accel
  if (starts_with(line, "SPDZ_") ) {
    int32_t v = 0;
    if (!parse_int_after_underscore(line, &v) || v <= 0) { send_help(); return; }
    app_motion_set_spd_z_mm_s((uint32_t)v);
    save_cfg();
    tx_str("OK\r\n");
    return;
  }
  if (starts_with(line, "ACLZ_") ) {
    int32_t a = 0;
    if (!parse_int_after_underscore(line, &a) || a <= 0) { send_help(); return; }
    app_motion_set_acl_z_mm_s2((uint32_t)a);
    save_cfg();
    tx_str("OK\r\n");
    return;
  }
  if (starts_with(line, "SPDX_") ) {
    int32_t v = 0;
    if (!parse_int_after_underscore(line, &v) || v <= 0) { send_help(); return; }
    app_motion_set_spd_x_deg_s((uint32_t)v);
    save_cfg();
    tx_str("OK\r\n");
    return;
  }
  if (starts_with(line, "ACLX_") ) {
    int32_t a = 0;
    if (!parse_int_after_underscore(line, &a) || a <= 0) { send_help(); return; }
    app_motion_set_acl_x_deg_s2((uint32_t)a);
    save_cfg();
    tx_str("OK\r\n");
    return;
  }
  if (starts_with(line, "SMLZ_") ) {
    int32_t mm = 0;
    if (!parse_int_after_underscore(line, &mm) || mm < 0) { send_help(); return; }
    app_motion_set_z_max_mm(mm);
    save_cfg();
    tx_str("OK\r\n");
    return;
  }

  // Homing bounce distance
  if (starts_with(line, "JMP_") ) {
    int32_t mm = 0;
    if (!parse_int_after_underscore(line, &mm) || mm < 0) { send_help(); return; }
    app_motion_set_z_jmp_mm((uint32_t)mm);
    save_cfg();
    tx_str("OK\r\n");
    return;
  }

  send_help();
}

void app_cmd_init(app_config_t *cfg) {
  g_cfg = cfg;
}

void app_cmd_on_rx(const uint8_t *data, uint32_t len) {
  for (uint32_t i = 0; i < len; i++) {
    uint16_t next = (uint16_t)((rx_w + 1u) % RX_RING_SIZE);
    if (next == rx_r) {
      // overflow -> drop
      continue;
    }
    rx_ring[rx_w] = data[i];
    rx_w = next;
  }
}

void app_cmd_task(void) {
  // Build lines separated by '\n' or '\r'
  static char line[96];
  static uint16_t line_len = 0;

  while (rx_r != rx_w) {
    uint8_t c = rx_ring[rx_r];
    rx_r = (uint16_t)((rx_r + 1u) % RX_RING_SIZE);

    if (c == '\n' || c == '\r') {
      if (line_len > 0) {
        line[line_len] = 0;
        process_line(line);
        line_len = 0;
      }
      continue;
    }

    if (line_len < (sizeof(line) - 1u)) {
      line[line_len++] = (char)c;
    } else {
      // line too long -> reset
      line_len = 0;
      send_help();
    }
  }
}
