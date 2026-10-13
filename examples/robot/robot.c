/*
** robot.c — arm data model + a canonical 6-DOF preset. See robot.h.
*/

#include "robot.h"

#define RAD(d) ((d) * 3.14159265358979323846f / 180.0f)

/* helpful link lengths (metres) for the canonical arm */
#define L_BASE    0.30f
#define L_UPPER   0.55f
#define L_ELBOW   0.15f
#define L_FOREARM 0.40f
#define L_TOOL    0.10f

int robot_dof(const robot_t *r) { return r->n; }

void robot_get_q(const robot_t *r, float q[]) {
  for (int i = 0; i < r->n; i++) q[i] = r->joints[i].q;
}

void robot_set_q(robot_t *r, const float q[]) {
  for (int i = 0; i < r->n; i++) robot_set_joint(r, i, q[i]);
}

void robot_set_joint(robot_t *r, int i, float val) {
  if (i < 0 || i >= r->n) return;
  joint_t *j = &r->joints[i];
  if (j->type == JOINT_REVOLUTE || j->type == JOINT_PRISMATIC) {
    if (val < j->q_min) val = j->q_min;
    if (val > j->q_max) val = j->q_max;
    j->q = val;
  }
}

void robot_home(robot_t *r) {
  for (int i = 0; i < r->n; i++) r->joints[i].q = r->joints[i].q_home;
}

/* ---- canonical 6-DOF anthropomorphic arm ---- */

static joint_t s_arm6[6] = {
  /*                 a         alpha       d         theta  q q_home q_min    q_max   */
  { "base",       -1, JOINT_REVOLUTE, 0.0f,    RAD(-90),  L_BASE,    0, 0, 0, RAD(-180), RAD(180)  },
  { "shoulder",    0, JOINT_REVOLUTE, L_UPPER, 0.0f,      0.0f,      0, 0, 0, RAD(-90),  RAD(90)   },
  { "elbow",       1, JOINT_REVOLUTE, L_ELBOW, 0.0f,      0.0f,      0, 0, 0, RAD(-150), RAD(150)  },
  { "wrist_roll",  2, JOINT_REVOLUTE, 0.0f,    RAD(-90),  L_FOREARM, 0, 0, 0, RAD(-180), RAD(180)  },
  { "wrist_pitch", 3, JOINT_REVOLUTE, 0.0f,    RAD(90),   0.0f,      0, 0, 0, RAD(-180), RAD(180)  },
  { "tool",        4, JOINT_REVOLUTE, 0.0f,    0.0f,      L_TOOL,    0, 0, 0, RAD(-180), RAD(180)  },
};

void robot_canonical_6dof(robot_t *r) {
  r->n = 6;
  r->joints = s_arm6;
}