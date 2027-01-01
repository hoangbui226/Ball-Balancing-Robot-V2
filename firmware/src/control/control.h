#pragma once

// Plate center in half pixels. view.py reads these from here.
constexpr int center_x = 167;
constexpr int center_y = 122;

// Set from view.py
extern volatile float servo_offset_deg[3];
extern volatile bool level_mode;

// Starts the servos and does the startup sweep. Returns false if PWM setup failed.
bool control_begin();

// Call once per frame with the ball position in half pixels
void control_step(int x, int y);
