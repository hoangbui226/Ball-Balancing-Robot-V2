#include "pid.h"

#include "esp32-hal.h"

#include <math.h>

static volatile float kp = 0.009f;
static volatile float ki = 0.0008f;
static volatile float kd = 0.007f;
static volatile float alpha = 0.8f;
static volatile float beta = 0.5f;
static volatile float phi_off = -20.0f;  // deg, the camera is slightly rotated against the arms

static float prev_d_x;
static float prev_d_y;
static float prev_err_x;
static float prev_err_y;
static float sum_err_x;
static float sum_err_y;
static uint32_t last_ms;
static int have_time;

void pid_set(float new_kp, float new_ki, float new_kd, float new_alpha, float new_beta, float new_phi_off)
{
  kp = fmaxf(new_kp, 0.0f);
  ki = fmaxf(new_ki, 0.0f);
  kd = fmaxf(new_kd, 0.0f);
  alpha = fminf(fmaxf(new_alpha, 0.01f), 1.0f);
  beta = fmaxf(new_beta, 0.0f);
  phi_off = new_phi_off;
  sum_err_x = 0.0f;  // start the integral over with the new ki
  sum_err_y = 0.0f;
}

void pid(float err_x, float err_y, float *theta_deg, float *phi_deg)
{
  uint32_t current_ms;
  float dt;
  float d_err_x;
  float d_err_y;
  float filtered_x;
  float filtered_y;
  float phi;
  float radius;

  current_ms = millis();
  if (!have_time || current_ms == last_ms) {
    dt = 0.001f;
    have_time = 1;
  } else {
    dt = (float)(current_ms - last_ms) / 1000.0f;
  }
  last_ms = current_ms;

  // I
  sum_err_x += err_x * dt;
  sum_err_y += err_y * dt;

  // D is noisy at 16 ms per frame, so only D goes through the low-pass filter
  d_err_x = alpha * (err_x - prev_err_x) / dt + (1.0f - alpha) * prev_d_x;
  d_err_y = alpha * (err_y - prev_err_y) / dt + (1.0f - alpha) * prev_d_y;

  filtered_x = kp * err_x + ki * sum_err_x + kd * d_err_x;
  filtered_y = kp * err_y + ki * sum_err_y + kd * d_err_y;

  phi = fmodf(atan2f(filtered_y, filtered_x) * 57.2957795f + phi_off, 360.0f); // direction
  if (phi < 0.0f) {
    phi += 360.0f;
  }
  radius = sqrtf(filtered_x * filtered_x + filtered_y * filtered_y); 
  *theta_deg = 18.0f * tanhf(beta * radius); // soft limit, max 18 deg
  *phi_deg = phi;

  prev_err_x = err_x;
  prev_err_y = err_y;
  prev_d_x = d_err_x;
  prev_d_y = d_err_y;
}
