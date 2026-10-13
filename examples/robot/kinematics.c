/*
** kinematics.c — FK / Jacobian / IK for serial robot chains. See kinematics.h.
*/

#include "kinematics.h"
#include <math.h>
#include <string.h>

#define M4(m, r, c) ((m)[(c) * 4 + (r)])

/* ---- joint effective DH params (fold in the joint variable) ---- */
static void joint_dh(const robot_t *r, int i, float q,
                     float *a, float *alpha, float *d, float *theta) {
  const joint_t *j = &r->joints[i];
  *a = j->a;
  *alpha = j->alpha;
  if (j->type == JOINT_REVOLUTE) {
    *theta = q;
    *d = j->d;
  } else if (j->type == JOINT_PRISMATIC) {
    *theta = j->theta;
    *d = q;
  } else { /* fixed */
    *theta = j->theta;
    *d = j->d;
  }
}

void dh_transform(mat4 out, float a, float alpha, float d, float theta) {
  mat4 rz, tz, tx, rx, tmp;
  mat4_rotation_z(rz, theta);
  mat4_translation(tz, 0.0f, 0.0f, d);
  mat4_translation(tx, a, 0.0f, 0.0f);
  mat4_rotation_x(rx, alpha);
  /* T = Rz * (Tz * (Tx * Rx)) — Rx applied first, then Tx, Tz, Rz. */
  mat4_mul(tmp, tx, rx);
  mat4_mul(tmp, tz, tmp);
  mat4_mul(out, rz, tmp);
}

void fk_frames(const robot_t *r, const float q[], mat4 frames[]) {
  mat4_identity(frames[0]);
  for (int i = 0; i < r->n; i++) {
    float a, alpha, d, theta;
    joint_dh(r, i, q[i], &a, &alpha, &d, &theta);
    mat4 t;
    dh_transform(t, a, alpha, d, theta);
    mat4_mul(frames[i + 1], frames[i], t);
  }
}

vec3 fk_end_position(const robot_t *r, const float q[]) {
  mat4 frames[ROBOT_MAX_JOINTS];
  fk_frames(r, q, frames);
  vec3 p = { M4(frames[r->n], 0, 3), M4(frames[r->n], 1, 3), M4(frames[r->n], 2, 3) };
  return p;
}

void fk_keypoints(const robot_t *r, const float q[], vec3 out[]) {
  mat4 frames[ROBOT_MAX_JOINTS];
  fk_frames(r, q, frames);
  for (int i = 0; i <= r->n; i++) {
    out[i].x = M4(frames[i], 0, 3);
    out[i].y = M4(frames[i], 1, 3);
    out[i].z = M4(frames[i], 2, 3);
  }
}

void jacobian_linear(const robot_t *r, const float q[], vec3 ee, float jac[]) {
  mat4 frames[ROBOT_MAX_JOINTS];
  fk_frames(r, q, frames);
  for (int j = 0; j < r->n; j++) {
    vec3 z = { M4(frames[j], 0, 2), M4(frames[j], 1, 2), M4(frames[j], 2, 2) };
    vec3 p = { M4(frames[j], 0, 3), M4(frames[j], 1, 3), M4(frames[j], 2, 3) };
    vec3 col = { 0, 0, 0 };
    if (r->joints[j].type == JOINT_REVOLUTE) {
      col = vec3_cross(z, vec3_sub(ee, p));
    } else if (r->joints[j].type == JOINT_PRISMATIC) {
      col = z;
    }
    jac[3 * j + 0] = col.x;
    jac[3 * j + 1] = col.y;
    jac[3 * j + 2] = col.z;
  }
}

/* ---- symmetric 3x3 inverse for the DLS normal equations ---- */
static int solve3x3_sym(float a, float b, float c, /* upper triangle of J J^T */
                        float d, float e,
                        float f, const float rhs[3], float x[3]) {
  /* A = [[a b c], [b d e], [c e f]] + lambda^2 I (SPD). */
  float det = a * (d * f - e * e) - b * (b * f - c * e) + c * (b * e - c * d);
  if (fabsf(det) < 1e-12f) return 0;
  float id = 1.0f / det;
  float i00 = (d * f - e * e) * id;
  float i11 = (a * f - c * c) * id;
  float i22 = (a * d - b * b) * id;
  float i01 = (c * e - b * f) * id;
  float i02 = (b * e - c * d) * id;
  float i12 = (b * c - a * e) * id;
  x[0] = i00 * rhs[0] + i01 * rhs[1] + i02 * rhs[2];
  x[1] = i01 * rhs[0] + i11 * rhs[1] + i12 * rhs[2];
  x[2] = i02 * rhs[0] + i12 * rhs[1] + i22 * rhs[2];
  return 1;
}

int ik_solve_position(const robot_t *r, const float q_start[], vec3 target,
                      int max_iter, float tol, float q_out[], float *err_out) {
  const float lambda2 = 1e-4f; /* squared damping */
  float q[ROBOT_MAX_JOINTS];
  memcpy(q, q_start, sizeof(float) * (size_t)r->n);

  float err = 0.0f;
  int iter = 0;
  for (iter = 0; iter < max_iter; iter++) {
    vec3 ee = fk_end_position(r, q);
    vec3 e = vec3_sub(target, ee);
    err = vec3_len(e);
    if (err <= tol) break;

    /* J (3xN), then A = J J^T + lambda^2 I */
    float jac[3 * ROBOT_MAX_JOINTS];
    jacobian_linear(r, q, ee, jac);
    float a = lambda2, d = lambda2, f = lambda2, b = 0.0f, c = 0.0f, e2 = 0.0f;
    for (int j = 0; j < r->n; j++) {
      float jx = jac[3 * j + 0], jy = jac[3 * j + 1], jz = jac[3 * j + 2];
      a += jx * jx; d += jy * jy; f += jz * jz;
      b += jx * jy; c += jx * jz; e2 += jy * jz;
    }
    float rhs[3] = { e.x, e.y, e.z };
    float y[3];
    if (!solve3x3_sym(a, b, c, d, e2, f, rhs, y)) break;

    for (int j = 0; j < r->n; j++) {
      float dq = jac[3 * j + 0] * y[0] + jac[3 * j + 1] * y[1] + jac[3 * j + 2] * y[2];
      q[j] += dq;
      /* clamp to limits (only meaningful for the variable joints) */
      if (r->joints[j].type != JOINT_FIXED) {
        if (q[j] < r->joints[j].q_min) q[j] = r->joints[j].q_min;
        if (q[j] > r->joints[j].q_max) q[j] = r->joints[j].q_max;
      }
    }
  }

  memcpy(q_out, q, sizeof(float) * (size_t)r->n);
  if (err_out) *err_out = err;
  return err <= tol ? 1 : 0;
}