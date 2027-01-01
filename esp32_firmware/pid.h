#ifndef PID_H
#define PID_H

// Error from the plate center in, plate tilt out (theta = how much, phi = which way, in degrees)
void pid(float err_x, float err_y, float *theta_deg, float *phi_deg);

// Change the gains while running. They go back to the values in pid.c after a reset.
void pid_set(float new_kp, float new_ki, float new_kd, float new_alpha, float new_beta, float new_phi_off);

#endif
