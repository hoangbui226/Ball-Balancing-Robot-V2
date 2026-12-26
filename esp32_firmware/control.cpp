// Servo control: ball position -> PID -> IK -> 3 servos (ported from STM32 main.c)
#include <Arduino.h>
#include "driver/ledc.h"
#include "control.h"
extern "C" {
#include "pid.h"
#include "ik.h"
}

// Servo pins: deg1 (120 arm), deg2 (+x arm), deg3 (240 arm)
static const int servo_pins[3] = {13, 14, 15};

// Servo PWM config: 50 Hz, 16 bits, 0.3 us steps
static const ledc_mode_t servo_speed_mode = LEDC_LOW_SPEED_MODE;
static const ledc_timer_t servo_timer = LEDC_TIMER_1;
static const ledc_channel_t servo_channels[3] = {LEDC_CHANNEL_2, LEDC_CHANNEL_3, LEDC_CHANNEL_4};
static const int servo_bits = 16;                  // 0.3 us steps

// Per-servo mechanical offset, added to every command (e.g. {0, 12, 0}: servo 2 always +12 deg).
// Set live by "L" (view.py Settings); its Save writes them here, flash to keep them after a reset.
volatile float servo_offset_deg[3] = {0.74f, -1.38f, -4.51f};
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
    uint32_t duty = (uint32_t)(deg_to_us(degs[i] + servo_offset_deg[i]) * ((1u << servo_bits) - 1) / 20000.0f);
    ledc_set_duty(servo_speed_mode, servo_channels[i], duty);
    ledc_update_duty(servo_speed_mode, servo_channels[i]);
  }
}

// Configure PWM 50 Hz on the 3 pins, no pulse yet
static bool servos_attach() {
  ledc_timer_config_t timer_cfg = {};
  timer_cfg.speed_mode = servo_speed_mode;
  timer_cfg.duty_resolution = (ledc_timer_bit_t)servo_bits;
  timer_cfg.timer_num = servo_timer;
  timer_cfg.freq_hz = 50;
  timer_cfg.clk_cfg = LEDC_AUTO_CLK;
  esp_err_t err = ledc_timer_config(&timer_cfg);
  for (int i = 0; err == ESP_OK && i < 3; i++) {
    ledc_channel_config_t channel_cfg = {};
    channel_cfg.gpio_num = servo_pins[i];
    channel_cfg.speed_mode = servo_speed_mode;
    channel_cfg.channel = servo_channels[i];
    channel_cfg.timer_sel = servo_timer;
    channel_cfg.duty = 0;
    err = ledc_channel_config(&channel_cfg);
  }
  if (err != ESP_OK) {
    Serial.printf("servo LEDC setup failed: 0x%x\n", err);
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
