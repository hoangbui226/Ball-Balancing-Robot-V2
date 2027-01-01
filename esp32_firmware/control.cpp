// Ball position in, servo angles out
#include <Arduino.h>
#include "driver/mcpwm_prelude.h"
#include "control.h"
extern "C" {
#include "pid.h"
#include "ik.h"
}

// 120 deg arm, +x arm, 240 deg arm
static const int servo_pins[3] = {13, 14, 15};

// MCPWM instead of LEDC: updating LEDC could wait for the end of the 20 ms period,
// and the camera dropped frames because of it.
static const uint32_t servo_tick_hz = 3200000;               // about 0.03 deg per tick
static const uint32_t servo_period_ticks = servo_tick_hz / 50; // 50 Hz, has to fit in 16 bits
static mcpwm_cmpr_handle_t servo_cmpr[3] = {};

// Trim in degrees so the plate is level at 90/90/90. Save in view.py writes them here.
volatile float servo_offset_deg[3] = {3.04f, 5.06f, -3.68f};
// True while Settings is open in view.py: hold level, ignore the ball
volatile bool level_mode = false;
static const int deadband = 5;             // half pixels

// 0..180 deg -> 500..2500 us
static float deg_to_us(float degrees) {
  return 500.0f + constrain(degrees, 0.0f, 180.0f) * 2000.0f / 180.0f;
}

static void servos_set_deg(float deg1, float deg2, float deg3) {
  const float degs[3] = {deg1, deg2, deg3};
  for (int i = 0; i < 3; i++) {
    uint32_t ticks = (uint32_t)(deg_to_us(degs[i] + servo_offset_deg[i]) * (servo_tick_hz / 1000000.0f));
    mcpwm_comparator_set_compare_value(servo_cmpr[i], ticks);
  }
}

// One timer for all three. Each pin goes high at the start of the period and low at its compare value.
static bool servos_attach() {
  mcpwm_timer_handle_t timer = nullptr;
  mcpwm_timer_config_t timer_cfg = {};
  timer_cfg.group_id = 0;
  timer_cfg.clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT;
  timer_cfg.resolution_hz = servo_tick_hz;
  timer_cfg.count_mode = MCPWM_TIMER_COUNT_MODE_UP;
  timer_cfg.period_ticks = servo_period_ticks;
  esp_err_t err = mcpwm_new_timer(&timer_cfg, &timer);
  for (int i = 0; err == ESP_OK && i < 3; i++) {
    mcpwm_oper_handle_t oper = nullptr;
    mcpwm_gen_handle_t gen = nullptr;
    mcpwm_operator_config_t oper_cfg = {};
    oper_cfg.group_id = 0;
    mcpwm_comparator_config_t cmpr_cfg = {};
    cmpr_cfg.flags.update_cmp_on_tez = true;  // apply at the next period, never mid-pulse
    mcpwm_generator_config_t gen_cfg = {};
    gen_cfg.gen_gpio_num = servo_pins[i];
    err = mcpwm_new_operator(&oper_cfg, &oper);
    if (err == ESP_OK) err = mcpwm_operator_connect_timer(oper, timer);
    if (err == ESP_OK) err = mcpwm_new_comparator(oper, &cmpr_cfg, &servo_cmpr[i]);
    if (err == ESP_OK) err = mcpwm_new_generator(oper, &gen_cfg, &gen);
    if (err == ESP_OK) err = mcpwm_comparator_set_compare_value(servo_cmpr[i], 0);
    if (err == ESP_OK)
      err = mcpwm_generator_set_action_on_timer_event(
          gen, MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH));
    if (err == ESP_OK)
      err = mcpwm_generator_set_action_on_compare_event(
          gen, MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, servo_cmpr[i], MCPWM_GEN_ACTION_LOW));
  }
  if (err == ESP_OK) err = mcpwm_timer_enable(timer);
  if (err == ESP_OK) err = mcpwm_timer_start_stop(timer, MCPWM_TIMER_START_NO_STOP);
  if (err != ESP_OK) {
    Serial.printf("servo MCPWM setup failed: 0x%x\n", err);
  }
  return err == ESP_OK;
}

// Level, all arms up, level again. Quick check that every servo turns the right way.
static void servos_startup() {
  servos_set_deg(90, 90, 90);
  delay(500);
  servos_set_deg(115, 115, 115);
  delay(500);
  servos_set_deg(90, 90, 90);
  delay(500);
}

void control_step(int x, int y) {
  if (level_mode) {
    servos_set_deg(90, 90, 90);  // the offsets may have changed
    return;
  }
  float err_x = x - center_x;
  float err_y = y - center_y;
  float theta;  // how much to tilt
  float phi;    // which way
  float deg1, deg2, deg3;

  // Subtract the deadband instead of just zeroing inside it, otherwise the error jumps
  // at the edge and D kicks
  err_x = err_x > deadband ? err_x - deadband : (err_x < -deadband ? err_x + deadband : 0.0f);
  err_y = err_y > deadband ? err_y - deadband : (err_y < -deadband ? err_y + deadband : 0.0f);
  pid(err_x, err_y, &theta, &phi);
  phi += 180.0f;
  if (phi >= 360.0f) {
    phi -= 360.0f;
  }
  if (ik_solve(theta, phi, &deg1, &deg2, &deg3)) {
    servos_set_deg(deg1, deg2, deg3);
  }
}

bool control_begin() {
  if (!servos_attach()) {
    return false;
  }
  servos_startup();
  return true;
}
