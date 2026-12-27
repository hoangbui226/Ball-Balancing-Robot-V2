#include "ik.h"

#include <math.h>

// Geometry in cm, measured in the V2 CAD (Ball Balancer V2.f3d)
static const float top_radius = 6.173f;     // ball joint center -> plate center
static const float upper_arm = 5.000f;      // link: horn-tip pivot -> ball joint center
static const float lower_arm = 4.500f;      // horn: servo shaft -> horn-tip pivot
static const float bottom_radius = 10.673f; // servo shaft -> center, horizontal
static const float height = 5.000f;         // ball joint plane - servo shaft plane, plate level
static const float max_theta = 20.0f;       // max plate tilt, deg (geometry reaches ~24)
static const float servo_level = 90.0f;     // servo deg with the horn level (output = servo_level + horn angle)
static const float sqrt3 = 1.73205080757f;
static const float deg_to_rad = 0.01745329252f;
static const float rad_to_deg = 57.2957795f;

static float prev_deg1;
static float prev_deg2;
static float prev_deg3;
static int held;

// keep the last valid solution
static void keep_last(float *deg1, float *deg2, float *deg3)
{
  if (held) {
    *deg1 = prev_deg1;
    *deg2 = prev_deg2;
    *deg3 = prev_deg3;
  }
}

// fix tip amount to (0, max_theta)
static float clamp_theta(float theta_deg)
{
  if (theta_deg < 0.0f) {
    return 0.0f;
  }
  if (theta_deg > max_theta) {
    return max_theta;
  }
  return theta_deg;
}

// plate normal vector (a, b, c) from theta and phi
static void plate_normal(float theta_deg, float phi_deg,
                         float *a, float *b, float *c)
{
  float theta = theta_deg * deg_to_rad;
  float phi = phi_deg * deg_to_rad;
  *a = sinf(theta) * cosf(phi);
  *b = sinf(theta) * sinf(phi);
  *c = cosf(theta);
}

// arm scales q1 and q3 and scale lengths d1, d2, d3
static int arm_scales(float a, float b, float c,
                      float *q1, float *q3,
                      float *d1, float *d2, float *d3)
{
  *q1 = a - sqrt3 * b;
  *q3 = a + sqrt3 * b;
  *d1 = sqrtf(4.0f * c * c + (*q1) * (*q1));
  *d2 = sqrtf(c * c + a * a);
  *d3 = sqrtf(4.0f * c * c + (*q3) * (*q3));
  if (*d1 < 1.0e-4f || *d2 < 1.0e-4f || *d3 < 1.0e-4f) {
    return 0;
  }
  return 1;
}

/* Place the three top (plate) joints. Returns 0 if any z is near zero. */
static int top_joints(float a, float c, float q1, float q3,
                      float d1, float d2, float d3,
                      float *x1, float *y1, float *z1,
                      float *x2, float *z2,
                      float *x3, float *y3, float *z3)
{
  *x1 = -(top_radius * c) / d1;
  *y1 = (sqrt3 * top_radius * c) / d1;
  *z1 = height + (top_radius * q1) / d1;
  *x2 = (top_radius * c) / d2;
  *z2 = height - (top_radius * a) / d2;
  *x3 = -(top_radius * c) / d3;
  *y3 = -(sqrt3 * top_radius * c) / d3;
  *z3 = height + (top_radius * q3) / d3;

  if (fabsf(*z1) < 1.0e-4f || fabsf(*z2) < 1.0e-4f || fabsf(*z3) < 1.0e-4f) {
    return 0;
  }
  return 1;
}

/* One arm, in its own vertical plane: servo shaft at (bottom_radius, 0), ball joint at (rho, z).
   Horn points inward. Returns its elevation in degrees (0 = level, + = up), 0 if unreachable.
   dx cos(B) + z sin(B) = k, from |horn tip - ball joint| = upper_arm. */
static int horn_angle(float rho, float z, float *out_deg)
{
  float dx = bottom_radius - rho;
  float k = (dx * dx + z * z + lower_arm * lower_arm - upper_arm * upper_arm) / (2.0f * lower_arm);
  float r = sqrtf(dx * dx + z * z);
  float ratio;

  if (r < 1.0e-4f) {
    return 0;
  }
  ratio = k / r;
  if (ratio > 1.0f || ratio < -1.0f) {
    return 0;
  }
  /* minus branch: the one through the level pose (horn level, link vertical) */
  *out_deg = (atan2f(z, dx) - acosf(ratio)) * rad_to_deg;
  return 1;
}

/* ---------- public entry ---------- */

int ik_solve(float theta_deg, float phi_deg, float *deg1, float *deg2, float *deg3)
{
  float a;
  float b;
  float c;
  float q1;
  float q3;
  float d1;
  float d2;
  float d3;
  float x1;
  float y1;
  float z1;
  float x2;
  float z2;
  float x3;
  float y3;
  float z3;
  float out1;
  float out2;
  float out3;

  theta_deg = clamp_theta(theta_deg);

  plate_normal(theta_deg, phi_deg, &a, &b, &c);

  if (!arm_scales(a, b, c, &q1, &q3, &d1, &d2, &d3)) {
    keep_last(deg1, deg2, deg3);
    return 0;
  }

  if (!top_joints(a, c, q1, q3, d1, d2, d3,
                  &x1, &y1, &z1, &x2, &z2, &x3, &y3, &z3)) {
    keep_last(deg1, deg2, deg3);
    return 0;
  }

  if (!horn_angle(sqrtf(x1 * x1 + y1 * y1), z1, &out1)
      || !horn_angle(x2, z2, &out2)
      || !horn_angle(sqrtf(x3 * x3 + y3 * y3), z3, &out3)) {
    keep_last(deg1, deg2, deg3);
    return 0;
  }

  /* horn angle -> servo deg; if the startup sweep moves the horns DOWN, use servo_level - out */
  out1 = servo_level + out1;
  out2 = servo_level + out2;
  out3 = servo_level + out3;
  prev_deg1 = out1;
  prev_deg2 = out2;
  prev_deg3 = out3;
  held = 1;
  *deg1 = out1;
  *deg2 = out2;
  *deg3 = out3;
  return 1;
}
