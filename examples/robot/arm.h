/*
** arm.h — a small headless motion/simulation engine on top of kinematic.h.
**
** The arm owns the joint state (q), a target state, a simulated clock and a
** per-joint speed cap. A "move" advances q toward target one time slice (dt)
** at a time via linear interpolation; each slice emits a line-based event to
** the injected output sink (no IO of its own, so it stays unit-testable).
**
** The event stream is the product of the headless runner: every input command
** (home / set / move / pose) logs its own invocation, then the resulting state
** — the world coordinates of every keypoint — with optional per-slice motion
** info (joint velocities + end-effector velocity) gated by debug.
*/

#ifndef ARM_H
#define ARM_H

#include "robot.h"
#include "kinematics.h"

/* variadic sink the arm writes events to; NULL/enabled=0 prints nothing. */
typedef void (*arm_printf_fn)(void *ud, const char *fmt, ...);

typedef struct {
  robot_t robot;
  int     n;

  float   q[ROBOT_MAX_JOINTS];      /* current joint variables */
  float   target[ROBOT_MAX_JOINTS]; /* commanded target variables */

  double  t;                        /* simulated clock (seconds) */
  double  dt;                       /* time slice (seconds) */
  float   speed;                    /* joint speed cap (rad/s or m/s) */
  float   tol;                      /* joint convergence tolerance */

  int     debug;                    /* 0 = concise, 1 = keypoints + motion */

  /* transient per-slice motion info (valid right after arm_step_once) */
  float   dq[ROBOT_MAX_JOINTS];     /* per-joint delta this slice */
  vec3    ee_vel;                   /* end-effector linear velocity (world) */

  arm_printf_fn sink;               /* event output (may be NULL) */
  void          *ud;
  int            enabled;           /* master switch for the sink */
} arm_t;

void arm_init(arm_t *a, robot_t *r);
void arm_set_output(arm_t *a, arm_printf_fn fn, void *ud); /* enable sink */
void arm_set_output_enabled(arm_t *a, int on);             /* gate all output */

/* emit a log line describing the caller's input command (the "execution logic") */
void arm_log_input(arm_t *a, const char *cmd);

/* emit a snapshot of the current state (world coords + optional motion) */
void arm_dump(arm_t *a);

/* instantaneous commands (snap: no motion info) */
void arm_home(arm_t *a);
int  arm_set_joint(arm_t *a, int i, float v); /* returns clamp-adjusted value */
void arm_set_q(arm_t *a, const float q[]);

/* animated commands: set target(s) then advance until converged */
int  arm_move_joint(arm_t *a, int i, float v);
void arm_move_q(arm_t *a, const float q[]);
int  arm_move_pose(arm_t *a, vec3 target); /* IK then animated move; 1=reached */

/* manual stepping: advance exactly one dt slice; returns 1 if still moving */
int  arm_step_once(arm_t *a);

/* query helpers */
double arm_time(const arm_t *a);
void   arm_get_q(const arm_t *a, float q[]);
vec3   arm_ee_position(const arm_t *a);

#endif /* ARM_H */