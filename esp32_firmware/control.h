#pragma once

// Plate center in camera half-pixels. Must match CENTER_X2, CENTER_Y2 in view.py.
// The camera also reports it as the ball position after the ball is lost for a while.
constexpr int center_x = 167;
constexpr int center_y = 122;

// Settings ("L on o1 o2 o3" from view.py): per-servo offsets in degrees, and level_mode = hold 90, 90, 90 + offsets
// instead of balancing.
extern volatile float servo_offset_deg[3];
extern volatile bool level_mode;

// Sets up the 3 servo PWM outputs and runs the startup sweep (ends with the plate level).
// Returns false if the LEDC setup failed.
bool control_begin();

// x, y: ball position in half-pixels. Call once per camera frame.
void control_step(int x, int y);
