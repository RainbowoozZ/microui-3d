/*
** math4.c — pure 3D math for the robot arm. See math4.h for conventions.
*/

#include "math4.h"
#include <math.h>

#define M4(m, r, c) ((m)[(c) * 4 + (r)])

/* ================= vec3 ================= */

vec3 vec3_add(vec3 a, vec3 b) { vec3 r = { a.x + b.x, a.y + b.y, a.z + b.z }; return r; }
vec3 vec3_sub(vec3 a, vec3 b) { vec3 r = { a.x - b.x, a.y - b.y, a.z - b.z }; return r; }
vec3 vec3_scale(vec3 a, float s) { vec3 r = { a.x * s, a.y * s, a.z * s }; return r; }

float vec3_dot(vec3 a, vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

vec3 vec3_cross(vec3 a, vec3 b) {
  vec3 r = {
    a.y * b.z - a.z * b.y,
    a.z * b.x - a.x * b.z,
    a.x * b.y - a.y * b.x,
  };
  return r;
}

float vec3_len(vec3 a) { return sqrtf(a.x * a.x + a.y * a.y + a.z * a.z); }

vec3 vec3_norm(vec3 a) {
  float l = vec3_len(a);
  if (l < 1e-12f) { vec3 z = { 0, 0, 0 }; return z; }
  return vec3_scale(a, 1.0f / l);
}

/* ================= mat4 constructors ================= */

void mat4_identity(mat4 m) {
  for (int i = 0; i < 16; i++) m[i] = 0.0f;
  m[0] = m[5] = m[10] = m[15] = 1.0f;
}

void mat4_translation(mat4 m, float x, float y, float z) {
  mat4_identity(m);
  m[12] = x; m[13] = y; m[14] = z;
}

void mat4_rotation_x(mat4 m, float rad) {
  float c = cosf(rad), s = sinf(rad);
  mat4_identity(m);
  M4(m, 1, 1) = c;  M4(m, 1, 2) = -s;
  M4(m, 2, 1) = s;  M4(m, 2, 2) = c;
}

void mat4_rotation_y(mat4 m, float rad) {
  float c = cosf(rad), s = sinf(rad);
  mat4_identity(m);
  M4(m, 0, 0) = c;  M4(m, 0, 2) = s;
  M4(m, 2, 0) = -s; M4(m, 2, 2) = c;
}

void mat4_rotation_z(mat4 m, float rad) {
  float c = cosf(rad), s = sinf(rad);
  mat4_identity(m);
  M4(m, 0, 0) = c;  M4(m, 0, 1) = -s;
  M4(m, 1, 0) = s;  M4(m, 1, 1) = c;
}

void mat4_axis_angle(mat4 m, vec3 axis, float angle) {
  /* Rodrigues' rotation formula about a unit axis. */
  float c = cosf(angle), s = sinf(angle), t = 1.0f - c;
  float x = axis.x, y = axis.y, z = axis.z;
  M4(m, 0, 0) = t * x * x + c;      M4(m, 0, 1) = t * x * y - s * z;  M4(m, 0, 2) = t * x * z + s * y;
  M4(m, 1, 0) = t * x * y + s * z;  M4(m, 1, 1) = t * y * y + c;      M4(m, 1, 2) = t * y * z - s * x;
  M4(m, 2, 0) = t * x * z - s * y;  M4(m, 2, 1) = t * y * z + s * x;  M4(m, 2, 2) = t * z * z + c;
  M4(m, 0, 3) = M4(m, 1, 3) = M4(m, 2, 3) = 0.0f;
  M4(m, 3, 0) = M4(m, 3, 1) = M4(m, 3, 2) = 0.0f;
  M4(m, 3, 3) = 1.0f;
}

/* ================= mat4 ops ================= */

void mat4_mul(mat4 out, const mat4 a, const mat4 b) {
  /* out = a * b (column-major, column vectors): apply a first, then b. */
  mat4 r;
  for (int c = 0; c < 4; c++) {
    for (int row = 0; row < 4; row++) {
      float s = 0.0f;
      for (int k = 0; k < 4; k++) s += M4(a, row, k) * M4(b, k, c);
      M4(r, row, c) = s;
    }
  }
  for (int i = 0; i < 16; i++) out[i] = r[i];
}

void mat4_inverse(mat4 out, const mat4 m) {
  /* Affine inverse: assumes last row is [0 0 0 1]. inv = [R^T | -R^T t]. */
  float rt[9];
  for (int r = 0; r < 3; r++)
    for (int c = 0; c < 3; c++)
      rt[c * 3 + r] = M4(m, r, c); /* transpose of R */

  float t[3] = { M4(m, 0, 3), M4(m, 1, 3), M4(m, 2, 3) };
  float nt[3];
  for (int r = 0; r < 3; r++) {
    nt[r] = 0.0f;
    for (int k = 0; k < 3; k++) nt[r] -= rt[r * 3 + k] * t[k];
  }

  for (int r = 0; r < 3; r++) {
    for (int c = 0; c < 3; c++) M4(out, r, c) = rt[r * 3 + c];
    M4(out, r, 3) = nt[r];
  }
  M4(out, 3, 0) = M4(out, 3, 1) = M4(out, 3, 2) = 0.0f;
  M4(out, 3, 3) = 1.0f;
}

void mat4_transform_pt(vec3 *out, const mat4 m, vec3 p) {
  vec3 r = {
    M4(m, 0, 0) * p.x + M4(m, 0, 1) * p.y + M4(m, 0, 2) * p.z + M4(m, 0, 3),
    M4(m, 1, 0) * p.x + M4(m, 1, 1) * p.y + M4(m, 1, 2) * p.z + M4(m, 1, 3),
    M4(m, 2, 0) * p.x + M4(m, 2, 1) * p.y + M4(m, 2, 2) * p.z + M4(m, 2, 3),
  };
  *out = r;
}

void mat4_transform_dir(vec3 *out, const mat4 m, vec3 d) {
  vec3 r = {
    M4(m, 0, 0) * d.x + M4(m, 0, 1) * d.y + M4(m, 0, 2) * d.z,
    M4(m, 1, 0) * d.x + M4(m, 1, 1) * d.y + M4(m, 1, 2) * d.z,
    M4(m, 2, 0) * d.x + M4(m, 2, 1) * d.y + M4(m, 2, 2) * d.z,
  };
  *out = r;
}

/* ================= quat ================= */

quat quat_identity(void) { quat q = { 0, 0, 0, 1 }; return q; }

quat quat_from_axis_angle(vec3 axis, float angle) {
  float half = angle * 0.5f;
  float s = sinf(half);
  quat q = { axis.x * s, axis.y * s, axis.z * s, cosf(half) };
  return q;
}

quat quat_mul(quat a, quat b) {
  quat q;
  q.w = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z;
  q.x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y;
  q.y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x;
  q.z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w;
  return q;
}

quat quat_norm(quat q) {
  float n = sqrtf(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
  if (n < 1e-12f) return quat_identity();
  float inv = 1.0f / n;
  q.x *= inv; q.y *= inv; q.z *= inv; q.w *= inv;
  return q;
}

quat quat_conj(quat q) { q.x = -q.x; q.y = -q.y; q.z = -q.z; return q; }

quat quat_slerp(quat a, quat b, float t) {
  a = quat_norm(a);
  b = quat_norm(b);
  float dot = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
  if (dot < 0.0f) { dot = -dot; b = quat_conj(b); }
  if (dot > 0.9995f) { /* nearly aligned: nlerp is stable and avoids acos edge */
    quat q = {
      a.x + t * (b.x - a.x),
      a.y + t * (b.y - a.y),
      a.z + t * (b.z - a.z),
      a.w + t * (b.w - a.w),
    };
    return quat_norm(q);
  }
  float theta0 = acosf(dot);
  float theta = theta0 * t;
  float s0 = sinf(theta0 - theta), s1 = sinf(theta);
  quat q = {
    (a.x * s0 + b.x * s1) / sinf(theta0),
    (a.y * s0 + b.y * s1) / sinf(theta0),
    (a.z * s0 + b.z * s1) / sinf(theta0),
    (a.w * s0 + b.w * s1) / sinf(theta0),
  };
  return quat_norm(q);
}

void quat_to_mat4(mat4 m, quat q) {
  q = quat_norm(q);
  float x = q.x, y = q.y, z = q.z, w = q.w;
  M4(m, 0, 0) = 1 - 2 * (y * y + z * z); M4(m, 0, 1) = 2 * (x * y - z * w);     M4(m, 0, 2) = 2 * (x * z + y * w);
  M4(m, 1, 0) = 2 * (x * y + z * w);     M4(m, 1, 1) = 1 - 2 * (x * x + z * z); M4(m, 1, 2) = 2 * (y * z - x * w);
  M4(m, 2, 0) = 2 * (x * z - y * w);     M4(m, 2, 1) = 2 * (y * z + x * w);     M4(m, 2, 2) = 1 - 2 * (x * x + y * y);
  M4(m, 0, 3) = M4(m, 1, 3) = M4(m, 2, 3) = 0.0f;
  M4(m, 3, 0) = M4(m, 3, 1) = M4(m, 3, 2) = 0.0f;
  M4(m, 3, 3) = 1.0f;
}

quat quat_from_mat4(const mat4 m) {
  float t = M4(m, 0, 0) + M4(m, 1, 1) + M4(m, 2, 2);
  quat q;
  if (t > 0.0f) {
    float s = sqrtf(t + 1.0f) * 2.0f;
    q.w = 0.25f * s;
    q.x = (M4(m, 2, 1) - M4(m, 1, 2)) / s;
    q.y = (M4(m, 0, 2) - M4(m, 2, 0)) / s;
    q.z = (M4(m, 1, 0) - M4(m, 0, 1)) / s;
  } else if (M4(m, 0, 0) > M4(m, 1, 1) && M4(m, 0, 0) > M4(m, 2, 2)) {
    float s = sqrtf(1.0f + M4(m, 0, 0) - M4(m, 1, 1) - M4(m, 2, 2)) * 2.0f;
    q.w = (M4(m, 2, 1) - M4(m, 1, 2)) / s;
    q.x = 0.25f * s;
    q.y = (M4(m, 0, 1) + M4(m, 1, 0)) / s;
    q.z = (M4(m, 0, 2) + M4(m, 2, 0)) / s;
  } else if (M4(m, 1, 1) > M4(m, 2, 2)) {
    float s = sqrtf(1.0f + M4(m, 1, 1) - M4(m, 0, 0) - M4(m, 2, 2)) * 2.0f;
    q.w = (M4(m, 0, 2) - M4(m, 2, 0)) / s;
    q.x = (M4(m, 0, 1) + M4(m, 1, 0)) / s;
    q.y = 0.25f * s;
    q.z = (M4(m, 1, 2) + M4(m, 2, 1)) / s;
  } else {
    float s = sqrtf(1.0f + M4(m, 2, 2) - M4(m, 0, 0) - M4(m, 1, 1)) * 2.0f;
    q.w = (M4(m, 1, 0) - M4(m, 0, 1)) / s;
    q.x = (M4(m, 0, 2) + M4(m, 2, 0)) / s;
    q.y = (M4(m, 1, 2) + M4(m, 2, 1)) / s;
    q.z = 0.25f * s;
  }
  return quat_norm(q);
}