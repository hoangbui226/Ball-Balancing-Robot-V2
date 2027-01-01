#ifndef IK_H
#define IK_H

/* Plate tilt (theta = how much, phi = which way) to servo angles in degrees.
   deg1, deg2, deg3 are the 120 deg, +x and 240 deg arms.
   Returns 0 if the plate can't reach that tilt. */
int ik_solve(float theta_deg, float phi_deg, float *deg1, float *deg2, float *deg3);

#endif
