/*
** test_math4.c — unit tests for the vec3 / mat4 / quat primitives in math4.h.
*/

#include "test.h"
#include "math4.h"

#define EPS 1e-4f
#define M4U(m, r, c) ((m)[(c) * 4 + (r)]) /* column-major element access */

static int mat4_near(const mat4 a, const mat4 b, float eps) {
  for (int i = 0; i < 16; i++) {
    if (fabsf(a[i] - b[i]) > eps) return 0;
  }
  return 1;
}

static int quat_same(quat a, quat b, float eps) {
  /* quaternions cover the same rotation under sign inversion */
  float d1 = fabsf(a.x - b.x) + fabsf(a.y - b.y) + fabsf(a.z - b.z) + fabsf(a.w - b.w);
  float d2 = fabsf(a.x + b.x) + fabsf(a.y + b.y) + fabsf(a.z + b.z) + fabsf(a.w + b.w);
  return d1 <= eps || d2 <= eps;
}

void test_math4(void) {
  /* --- vec3 --- */
  vec3 a = { 1, 2, 3 };
  vec3 b = { 4, 5, 6 };
  vec3 s = vec3_add(a, b);
  T_CHECK_NEAR(s.x, 5, EPS);
  T_CHECK_NEAR(s.y, 7, EPS);
  T_CHECK_NEAR(s.z, 9, EPS);
  vec3 d = vec3_sub(a, b);
  T_CHECK_NEAR(d.x, -3, EPS);
  T_CHECK_NEAR(d.y, -3, EPS);
  T_CHECK_NEAR(d.z, -3, EPS);
  T_CHECK_NEAR(vec3_dot(a, b), 32, EPS);
  vec3 c = vec3_cross((vec3){1,0,0}, (vec3){0,1,0});
  T_CHECK_NEAR(c.x, 0, EPS);
  T_CHECK_NEAR(c.y, 0, EPS);
  T_CHECK_NEAR(c.z, 1, EPS);
  T_CHECK_NEAR(vec3_len((vec3){3,0,4}), 5, EPS);
  vec3 n = vec3_norm((vec3){3,0,4});
  T_CHECK_NEAR(n.x, 0.6f, EPS);
  T_CHECK_NEAR(n.z, 0.8f, EPS);
  vec3 zn = vec3_norm((vec3){0,0,0});
  T_CHECK_NEAR(zn.x, 0, EPS);
  T_CHECK_NEAR(zn.y, 0, EPS);
  T_CHECK_NEAR(zn.z, 0, EPS);

  /* --- mat4 identity / translation --- */
  mat4 ident, t;
  mat4_identity(ident);
  vec3 p = { 1, 2, 3 }, o;
  mat4_transform_pt(&o, ident, p);
  T_CHECK_NEAR(o.x, 1, EPS);
  T_CHECK_NEAR(o.y, 2, EPS);
  T_CHECK_NEAR(o.z, 3, EPS);

  mat4_translation(t, 2, 0, 0);
  mat4_transform_pt(&o, t, (vec3){0,0,0});
  T_CHECK_NEAR(o.x, 2, EPS);
  T_CHECK_NEAR(o.y, 0, EPS);
  T_CHECK_NEAR(o.z, 0, EPS);

  /* --- rotation about Z maps +X -> +Y --- */
  mat4 rz;
  mat4_rotation_z(rz, 3.14159265358979323846f / 2.0f);
  mat4_transform_pt(&o, rz, (vec3){1,0,0});
  T_CHECK_NEAR(o.x, 0, EPS);
  T_CHECK_NEAR(o.y, 1, EPS);
  T_CHECK_NEAR(o.z, 0, EPS);
  /* direction is unaffected by the (zero) translation column */
  vec3 dir;
  mat4_transform_dir(&dir, rz, (vec3){0,0,1});
  T_CHECK_NEAR(dir.x, 0, EPS);
  T_CHECK_NEAR(dir.y, 0, EPS);
  T_CHECK_NEAR(dir.z, 1, EPS);

  /* --- axis-angle matches rotation_z for +Z axis --- */
  mat4 aa;
  mat4_axis_angle(aa, (vec3){0,0,1}, 3.14159265358979323846f / 2.0f);
  T_CHECK(mat4_near(aa, rz, EPS));

  /* --- mat4_mul: a then b --- */
  mat4 ta, tb, prod;
  mat4_translation(ta, 1, 0, 0);
  mat4_translation(tb, 2, 0, 0);
  mat4_mul(prod, ta, tb); /* apply ta first, then tb */
  mat4_transform_pt(&o, prod, (vec3){0,0,0});
  T_CHECK_NEAR(o.x, 3, EPS);

  /* --- mat4_inverse round-trip --- */
  mat4 m, inv, back;
  mat4_axis_angle(m, (vec3){0,1,0}, 0.7f);
  M4U(m, 0, 3) = 1.0f; M4U(m, 1, 3) = 2.0f; M4U(m, 2, 3) = 3.0f;
  mat4_inverse(inv, m);
  mat4_mul(back, m, inv);
  T_CHECK(mat4_near(back, ident, 1e-3f));
  vec3 pt = { 0.5f, -1.2f, 3.3f }, rt;
  mat4_transform_pt(&rt, m, pt);
  mat4_transform_pt(&o, inv, rt);
  T_CHECK_NEAR(o.x, pt.x, 1e-3f);
  T_CHECK_NEAR(o.y, pt.y, 1e-3f);
  T_CHECK_NEAR(o.z, pt.z, 1e-3f);

  /* --- quaternions --- */
  quat qz = quat_from_axis_angle((vec3){0,0,1}, 1.0f);
  quat qi = quat_identity();
  quat qc = quat_mul(qz, quat_conj(qz));
  T_CHECK(quat_same(qc, qi, 1e-4f));

  quat qx = quat_from_axis_angle((vec3){1,0,0}, 0.5f);
  mat4 mq, mqx;
  quat_to_mat4(mq, qz);
  mat4_axis_angle(mqx, (vec3){0,0,1}, 1.0f);
  T_CHECK(mat4_near(mq, mqx, EPS));
  quat_to_mat4(mq, qx);
  mat4_axis_angle(mqx, (vec3){1,0,0}, 0.5f);
  T_CHECK(mat4_near(mq, mqx, EPS));

  /* quat<->mat4 round trip (up to sign) */
  quat back_q = quat_from_mat4(mq);
  T_CHECK(quat_same(back_q, qx, 1e-4f));

  /* slerp endpoints and midpoint continuity */
  quat s0 = quat_slerp(qi, qx, 0.0f);
  quat s1 = quat_slerp(qi, qx, 1.0f);
  quat sm = quat_slerp(qi, qx, 0.5f);
  T_CHECK(quat_same(s0, qi, 1e-4f));
  T_CHECK(quat_same(s1, qx, 1e-4f));
  /* midpoint must be a unit quaternion */
  float nm = sm.x * sm.x + sm.y * sm.y + sm.z * sm.z + sm.w * sm.w;
  T_CHECK_NEAR(nm, 1.0f, 1e-4f);

  /* slerp on nearly-identical inputs is stable (nlerp branch) */
  quat qa = quat_from_axis_angle((vec3){0,0,1}, 1.0f);
  quat qb = quat_from_axis_angle((vec3){0,0,1}, 1.0f + 1e-4f);
  quat sni = quat_slerp(qa, qb, 0.5f);
  float nni = sni.x * sni.x + sni.y * sni.y + sni.z * sni.z + sni.w * sni.w;
  T_CHECK_NEAR(nni, 1.0f, 1e-4f);
}