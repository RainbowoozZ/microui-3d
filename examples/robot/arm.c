/*
** arm.c — headless motion/simulation engine on top of kinematics.h. See arm.h.
*/

#include "arm.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <math.h>

/* ---- output plumbing ---- */

static void emit(arm_t *a, const char *fmt, ...) {
  if (!a->enabled || !a->sink) return;
  char buf[768];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof buf, fmt, ap);
  va_end(ap);
  a->sink(a->ud, "%s", buf);
}

void arm_set_output(arm_t *a, arm_printf_fn fn, void *ud) {
  a->sink = fn;
  a->ud = ud;
  a->enabled = (fn != NULL);
}

void arm_set_output_enabled(arm_t *a, int on) { a->enabled = on; }

/* ---- init / query ---- */

void arm_init(arm_t *a, robot_t *r) {
  memset(a, 0, sizeof *a);
  a->robot = *r;
  a->n = robot_dof(r);
  a->dt = 0.05;    /* 50 ms time slice */
  a->speed = 0.6f; /* 0.6 rad/s joint speed cap */
  a->tol = 1e-3f;  /* joint convergence tolerance */
  a->debug = 1;
  robot_home(&a->robot);
  robot_get_q(&a->robot, a->q);
  memcpy(a->target, a->q, sizeof(float) * (size_t)a->n);
  a->ee_vel = (vec3){0, 0, 0};
}

double arm_time(const arm_t *a) { return a->t; }

void arm_get_q(const arm_t *a, float q[]) {
  for (int i = 0; i < a->n; i++) q[i] = a->q[i];
}

vec3 arm_ee_position(const arm_t *a) {
  return fk_end_position(&a->robot, a->q);
}

static void sync_robot_q(arm_t *a) { robot_set_q(&a->robot, a->q); }

/* ---- event emission ---- */

void arm_log_input(arm_t *a, const char *cmd) {
  emit(a, "# [input ] t=%.4f  %s", a->t, cmd);
}

/* Clamp a target to the joint's limits for the variable joints. */
static float clamp_target(const arm_t *a, int i, float v) {
  const joint_t *j = &a->robot.joints[i];
  if (j->type == JOINT_FIXED) return j->theta;
  if (v < j->q_min) v = j->q_min;
  if (v > j->q_max) v = j->q_max;
  return v;
}

/* print one slice: state line, then (debug) motion + world keypoints */
void arm_dump(arm_t *a) {
  char qb[512];
  size_t off = 0;
  for (int i = 0; i < a->n; i++) {
    off += (size_t)snprintf(qb + off, sizeof(qb) - off, i ? " % 7.4f" : "% 7.4f",
                            (double)a->q[i]);
  }
  emit(a, "  [state] t=%.4f  q=[%s ]", a->t, qb);

  if (!a->debug) return;

  /* motion info only when a slice actually moved */
  int moving = 0;
  for (int i = 0; i < a->n; i++) if (fabsf(a->dq[i]) > 0.0f) moving = 1;
  if (moving) {
    char vb[512];
    size_t v = 0;
    float iv = (float)(1.0 / a->dt);
    for (int i = 0; i < a->n; i++) {
      v += (size_t)snprintf(vb + v, sizeof(vb) - v, i ? " % 7.4f" : "% 7.4f",
                            (double)(a->dq[i] * iv));
    }
    emit(a, "    motion: qvel=[%s ]  ee_vel=(% 7.4f % 7.4f % 7.4f) m/s",
         vb, (double)a->ee_vel.x, (double)a->ee_vel.y, (double)a->ee_vel.z);
  }

  vec3 kp[ROBOT_MAX_JOINTS + 1];
  fk_keypoints(&a->robot, a->q, kp);
  emit(a, "    keypoints (world):");
  for (int i = 0; i < a->n; i++) {
    emit(a, "      %-12s ( % 8.4f  % 8.4f  % 8.4f )",
         a->robot.joints[i].name,
         (double)kp[i].x, (double)kp[i].y, (double)kp[i].z);
  }
  emit(a, "      %-12s ( % 8.4f  % 8.4f  % 8.4f )",
       "ee", (double)kp[a->n].x, (double)kp[a->n].y, (double)kp[a->n].z);
}

/* ---- instantaneous commands ---- */

void arm_home(arm_t *a) {
  robot_home(&a->robot);
  robot_get_q(&a->robot, a->q);
  memcpy(a->target, a->q, sizeof(float) * (size_t)a->n);
  memset(a->dq, 0, sizeof(float) * (size_t)a->n);
  a->ee_vel = (vec3){0, 0, 0};
  arm_dump(a);
}

int arm_set_joint(arm_t *a, int i, float v) {
  if (i < 0 || i >= a->n) return 0;
  float clamped = clamp_target(a, i, v);
  a->q[i] = clamped;
  a->target[i] = clamped;
  sync_robot_q(a);
  memset(a->dq, 0, sizeof(float) * (size_t)a->n);
  a->ee_vel = (vec3){0, 0, 0};
  arm_dump(a);
  return 1;
}

void arm_set_q(arm_t *a, const float q[]) {
  for (int i = 0; i < a->n; i++) {
    a->q[i] = clamp_target(a, i, q[i]);
    a->target[i] = a->q[i];
  }
  sync_robot_q(a);
  memset(a->dq, 0, sizeof(float) * (size_t)a->n);
  a->ee_vel = (vec3){0, 0, 0};
  arm_dump(a);
}

/* ---- animated moves ---- */

int arm_step_once(arm_t *a) {
  float maxstep = a->speed * (float)a->dt;
  float dq[ROBOT_MAX_JOINTS];
  memset(dq, 0, sizeof(float) * (size_t)a->n);

  int moving = 0;
  for (int i = 0; i < a->n; i++) {
    float d = a->target[i] - a->q[i];
    if (fabsf(d) > a->tol) {
      dq[i] = (fabsf(d) < maxstep) ? d : (d > 0.0f ? maxstep : -maxstep);
      moving = 1;
    }
  }
  if (!moving) return 0;

  /* motion info (joint velocities from the commanded delta; EE velocity = J dq/dt) */
  vec3 ee = fk_end_position(&a->robot, a->q);
  float jac[3 * ROBOT_MAX_JOINTS];
  jacobian_linear(&a->robot, a->q, ee, jac);
  float ex = 0.0f, ey = 0.0f, ez = 0.0f;
  for (int j = 0; j < a->n; j++) {
    a->dq[j] = dq[j];
    ex += jac[3 * j + 0] * dq[j];
    ey += jac[3 * j + 1] * dq[j];
    ez += jac[3 * j + 2] * dq[j];
  }
  float iv = (float)(1.0 / a->dt);
  a->ee_vel = (vec3){ ex * iv, ey * iv, ez * iv };

  for (int i = 0; i < a->n; i++) a->q[i] += dq[i];
  sync_robot_q(a);
  a->t += a->dt;
  arm_dump(a);
  return 1;
}

static void move_to_converged(arm_t *a) {
  /* guard against an unbounded loop on a misconfigured arm */
  int guard = 0;
  while (arm_step_once(a) && ++guard < 1000000) { /* step emits each slice */ }
}

int arm_move_joint(arm_t *a, int i, float v) {
  if (i < 0 || i >= a->n) return 0;
  a->target[i] = clamp_target(a, i, v);
  move_to_converged(a);
  return fabsf(a->target[i] - a->q[i]) <= a->tol;
}

void arm_move_q(arm_t *a, const float q[]) {
  for (int i = 0; i < a->n; i++) a->target[i] = clamp_target(a, i, q[i]);
  move_to_converged(a);
}

int arm_move_pose(arm_t *a, vec3 target) {
  float q0[ROBOT_MAX_JOINTS], q_out[ROBOT_MAX_JOINTS], err;
  arm_get_q(a, q0);
  int ok = ik_solve_position(&a->robot, q0, target, 200, 1e-3f, q_out, &err);
  if (!ok) {
    emit(a, "# [ik    ] t=%.4f  unreachable target (%.4f, %.4f, %.4f), residual %.4f",
         a->t, (double)target.x, (double)target.y, (double)target.z, (double)err);
    return 0;
  }
  /* clamp the IK result and drive the arm toward it */
  for (int i = 0; i < a->n; i++) a->target[i] = clamp_target(a, i, q_out[i]);
  move_to_converged(a);
  return 1;
}