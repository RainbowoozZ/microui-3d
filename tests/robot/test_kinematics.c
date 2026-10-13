/*
** test_kinematics.c — unit tests for FK / Jacobian / IK (kinematics.h).
** Guards the two hard invariants of the DH chain:
**   1. consecutive keypoint distance == the joint's DH link length (any pose)
**   2. the linear Jacobian matches numeric finite differences of FK
** plus a closed-form planar 2R arm, a prismatic column, and an IK round-trip.
*/

#include "test.h"
#include "kinematics.h"

#define EPS 1e-4f

static float dist(vec3 a, vec3 b) {
  vec3 d = vec3_sub(a, b);
  return vec3_len(d);
}

static int mat4_is_identity(const mat4 m, float eps) {
  const float id[16] = { 1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1 };
  for (int i = 0; i < 16; i++) {
    if (fabsf(m[i] - id[i]) > eps) return 0;
  }
  return 1;
}

void test_kinematics(void) {
  robot_t r;
  robot_canonical_6dof(&r);

  /* dh_transform with zero rotation composes Tz(d) then Tx(a): (a, 0, d) */
  mat4 t;
  dh_transform(t, 1.0f, 0.0f, 2.0f, 0.0f);
  vec3 o;
  mat4_transform_pt(&o, t, (vec3){0,0,0});
  T_CHECK_NEAR(o.x, 1.0f, EPS);
  T_CHECK_NEAR(o.y, 0.0f, EPS);
  T_CHECK_NEAR(o.z, 2.0f, EPS);

  /* fk_frames: base frame is identity; keypoints agree with end position */
  float qhome[6] = {0,0,0,0,0,0};
  mat4 frames[7];
  fk_frames(&r, qhome, frames);
  T_CHECK(mat4_is_identity(frames[0], EPS));

  vec3 kp[7];
  fk_keypoints(&r, qhome, kp);
  T_CHECK_NEAR(kp[0].x, 0, EPS);
  T_CHECK_NEAR(kp[0].y, 0, EPS);
  T_CHECK_NEAR(kp[0].z, 0, EPS);
  T_CHECK_NEAR(kp[6].x, frames[6][12], EPS);
  T_CHECK_NEAR(kp[6].y, frames[6][13], EPS);
  T_CHECK_NEAR(kp[6].z, frames[6][14], EPS);

  vec3 ee = fk_end_position(&r, qhome);
  T_CHECK_NEAR(ee.x, kp[6].x, EPS);
  T_CHECK_NEAR(ee.y, kp[6].y, EPS);
  T_CHECK_NEAR(ee.z, kp[6].z, EPS);

  /* link-length invariant holds across arbitrary poses (DH translation is affine) */
  {
    float q[6] = { 0.3f, -0.5f, 1.1f, 2.0f, -1.0f, 0.7f };
    vec3 k[7];
    fk_keypoints(&r, q, k);
    /* per-joint link length = sqrt(a^2 + d^2) */
    T_CHECK_NEAR(dist(k[0], k[1]), 0.30f, EPS); /* base: d=L_BASE */
    T_CHECK_NEAR(dist(k[1], k[2]), 0.55f, EPS); /* shoulder: a=L_UPPER */
    T_CHECK_NEAR(dist(k[2], k[3]), 0.15f, EPS); /* elbow: a=L_ELBOW */
    T_CHECK_NEAR(dist(k[3], k[4]), 0.40f, EPS); /* wrist_roll: d=L_FOREARM */
    T_CHECK_NEAR(dist(k[4], k[5]), 0.00f, EPS); /* wrist_pitch: pure rotation */
    T_CHECK_NEAR(dist(k[5], k[6]), 0.10f, EPS); /* tool: d=L_TOOL */
  }

  /* ---- planar 2R arm: closed-form FK ---- */
  {
    joint_t j2[2] = {
      { "j0", -1, JOINT_REVOLUTE, 1.0f, 0.0f, 0.0f, 0.0f, 0, 0, -3.14159f, 3.14159f },
      { "j1",  0, JOINT_REVOLUTE, 1.0f, 0.0f, 0.0f, 0.0f, 0, 0, -3.14159f, 3.14159f },
    };
    robot_t r2 = { 2, j2 };
    float t1 = 0.4f, t2 = 0.9f;
    float q2[2] = { t1, t2 };
    vec3 p = fk_end_position(&r2, q2);
    T_CHECK_NEAR(p.x, cosf(t1) + cosf(t1 + t2), EPS);
    T_CHECK_NEAR(p.y, sinf(t1) + sinf(t1 + t2), EPS);
    T_CHECK_NEAR(p.z, 0.0f, EPS);
  }

  /* ---- Jacobian: prismatic column is the joint's z-axis ---- */
  {
    joint_t jp[1] = {
      { "slide", -1, JOINT_PRISMATIC, 0.0f, 0.0f, 0.5f, 0.0f, 0, 0, -1.0f, 1.0f },
    };
    robot_t rp = { 1, jp };
    float qp[1] = { 0.0f };
    vec3 p = fk_end_position(&rp, qp);
    float jac[3];
    jacobian_linear(&rp, qp, p, jac);
    T_CHECK_NEAR(jac[0], 0, EPS);
    T_CHECK_NEAR(jac[1], 0, EPS);
    T_CHECK_NEAR(jac[2], 1, EPS);
  }

  /* ---- Jacobian matches finite differences for the 6-DOF arm ---- */
  {
    float q[6] = { 0.2f, -0.4f, 0.6f, 0.8f, -0.3f, 0.5f };
    vec3 base = fk_end_position(&r, q);
    float jac[3 * 6];
    jacobian_linear(&r, q, base, jac);
    const float h = 1e-3f;
    for (int j = 0; j < 6; j++) {
      float qp[6], qm[6];
      for (int k = 0; k < 6; k++) { qp[k] = q[k]; qm[k] = q[k]; }
      qp[j] += h;
      qm[j] -= h;
      vec3 pp = fk_end_position(&r, qp);
      vec3 pm = fk_end_position(&r, qm);
      float dx = (pp.x - pm.x) / (2 * h);
      float dy = (pp.y - pm.y) / (2 * h);
      float dz = (pp.z - pm.z) / (2 * h);
      T_CHECK_NEAR(jac[3 * j + 0], dx, 1e-2f);
      T_CHECK_NEAR(jac[3 * j + 1], dy, 1e-2f);
      T_CHECK_NEAR(jac[3 * j + 2], dz, 1e-2f);
    }
  }

  /* ---- IK round-trip: a reachable target is recovered from a cold start ---- */
  {
    float q_true[6] = { 0.5f, 0.8f, 1.2f, 0.6f, -0.4f, 0.9f };
    vec3 target = fk_end_position(&r, q_true);
    float q0[6] = { 0, 0, 0, 0, 0, 0 };
    float q_out[6], err;
    int ok = ik_solve_position(&r, q0, target, 200, 1e-3f, q_out, &err);
    T_CHECK(ok);
    T_CHECK(err <= 1e-3f);
    vec3 reached = fk_end_position(&r, q_out);
    T_CHECK_NEAR(reached.x, target.x, 1e-2f);
    T_CHECK_NEAR(reached.y, target.y, 1e-2f);
    T_CHECK_NEAR(reached.z, target.z, 1e-2f);
  }
}