// Servo control: ball position -> PID -> IK -> 3 servos (ported from STM32 main.c)
#include <Arduino.h>
#include "driver/mcpwm_prelude.h"
#include "control.h"
extern "C" {
#include "pid.h"
#include "ik.h"
}

// Servo pins: deg1 (120 arm), deg2 (+x arm), deg3 (240 arm)
static const int servo_pins[3] = {13, 14, 15};

// Servo PWM: MCPWM, 50 Hz. A new pulse width is a register write that takes effect at the next period;
// LEDC's update waited up to a whole 20 ms period and blocked the camera's interrupts meanwhile.
static const uint32_t servo_tick_hz = 3200000;               // 0.3125 us steps (~0.03 deg)
static const uint32_t servo_period_ticks = servo_tick_hz / 50; // 20 ms (the timer period is 16-bit: <= 65535)
static mcpwm_cmpr_handle_t servo_cmpr[3] = {};

// Per-servo mechanical offset, added to every command (e.g. {0, 12, 0}: servo 2 always +12 deg).
// Set live by "L" (view.py Settings); its Save writes them here, flash to keep them after a reset.
volatile float servo_offset_deg[3] = {3.04f, 5.06f, -3.68f};
// Settings mode ("L 1 ..."): hold the startup pose (90, 90, 90 + offsets) and ignore the ball
volatile bool level_mode = false;
static const int deadband = 5;             // half pixels; subtracted, so a big one weakens P near center

// 0..180 deg -> 500..2500 us
static float deg_to_us(float degrees) {
  return 500.0f + constrain(degrees, 0.0f, 180.0f) * 2000.0f / 180.0f;
}

// Set the 3 servos, 0..180 deg (+ offset)
static void servos_set_deg(float deg1, float deg2, float deg3) {
  const float degs[3] = {deg1, deg2, deg3};
  for (int i = 0; i < 3; i++) {
    uint32_t ticks = (uint32_t)(deg_to_us(degs[i] + servo_offset_deg[i]) * (servo_tick_hz / 1000000.0f));
    mcpwm_comparator_set_compare_value(servo_cmpr[i], ticks);
  }
}

// Configure PWM 50 Hz on the 3 pins: one timer, one operator per servo; pin high at period start, low at its compare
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
    cmpr_cfg.flags.update_cmp_on_tez = true;  // new width starts with the next period: never a cut pulse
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

// Startup: level (90), all horns up to 105 (direction check), level again
static void servos_startup() {
  servos_set_deg(90, 90, 90);
  delay(500);
  servos_set_deg(115, 115, 115);
  delay(500);
  servos_set_deg(90, 90, 90);
  delay(500);
}

// One control step per frame: error from the plate center -> deadband -> PID -> IK -> servos
void control_step(int x, int y) {
  if (level_mode) {
    servos_set_deg(90, 90, 90);  // offsets may have just changed
    return;
  }
  float err_x = x - center_x;
  float err_y = y - center_y;
  float theta;  // tilt amount
  float phi;    // tilt direction
  float deg1, deg2, deg3;  // servo degrees

  // Subtract the deadband (no 0 -> 13 step at its edge, that step kicked the D term)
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

// Setup PWM + startup sweep
bool control_begin() {
  if (!servos_attach()) {
    return false;
  }
  servos_startup();
  return true;
}
