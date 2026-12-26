#ifndef PID_H
#define PID_H

/* err_x and err_y are pixels from the plate center, after the deadband.
   theta_deg is the lean amount and phi_deg is its direction, both in degrees.
   ik_solve consumes those two angles. */
void pid(float err_x, float err_y, float *theta_deg, float *phi_deg);

/* Live tuning ("P" command from view.py). Lost on reset: copy good values into pid.c. */
void pid_set(float new_kp, float new_ki, float new_kd, float new_alpha, float new_beta, float new_phi_off);

#endif
