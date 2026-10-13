/*
** kinematics.h — forward kinematics, Jacobian and inverse kinematics for a
** serial robot chain (pure, no IO/Lua). All positions are in the base frame.
*/

#ifndef KINEMATICS_H
#define KINEMATICS_H

#include "math4.h"
#include "robot.h"

/* classical DH transform: T = RotZ(theta) * TransZ(d) * TransX(a) * RotX(alpha) */
void dh_transform(mat4 out, float a, float alpha, float d, float theta);

/* Forward kinematics: frames[0..n] (base frame + one per joint + end effector),
   all relative to the base. q[] has n joint variables; frames holds n+1 mats. */
void fk_frames(const robot_t *r, const float q[], mat4 frames[]);

/* End-effector position (translation of frames[n]). */
vec3 fk_end_position(const robot_t *r, const float q[]);

/* Keypoints in world/base coords: out[0]=base origin (0,0,0),
   out[i]=joint i origin, out[n]=end effector. out holds n+1 vec3. */
void fk_keypoints(const robot_t *r, const float q[], vec3 out[]);

/* 3xN linear Jacobian (column-major: jac[3*j + r] = d EE_r / d q_j).
   `ee` is the current end-effector position (base frame). */
void jacobian_linear(const robot_t *r, const float q[], vec3 ee, float jac[]);

/* Position-only IK via damped least squares. Writes the solution to q_out and
   the residual error to err_out; returns 1 on convergence within tol, else 0. */
int ik_solve_position(const robot_t *r, const float q_start[], vec3 target,
                      int max_iter, float tol, float q_out[], float *err_out);

#endif /* KINEMATICS_H */