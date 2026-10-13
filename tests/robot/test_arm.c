/*
** test_arm.c — unit tests for the headless arm motion engine (arm.h).
** Uses a counting sink (no IO) to confirm the event stream stays a no-crash
** no-op when disabled and that the moves converge as documented.
*/

#include "test.h"
#include "arm.h"

static int g_lines;
static void count_sink(void *ud, const char *fmt, ...) {
  (void)fmt;
  (*(int *)ud)++;
}

static void setup(arm_t *a) {
  robot_t r;
  robot_canonical_6dof(&r);
  arm_init(a, &r);
  g_lines = 0;
  arm_set_output(a, count_sink, &g_lines);
}

void test_arm(void) {
  arm_t a;
  setup(&a);

  /* init: homed, six joints, clock starts at zero */
  T_CHECK(a.n == 6);
  T_CHECK_NEAR((float)a.t, 0.0f, 1e-9f);
  for (int i = 0; i < 6; i++) T_CHECK_NEAR(a.q[i], a.robot.joints[i].q_home, 1e-6f);

  /* set_joint clamps to the joint's limits */
  arm_set_joint(&a, 1, 999.0f);
  T_CHECK_NEAR(a.q[1], a.robot.joints[1].q_max, 1e-6f);
  arm_set_joint(&a, 1, -999.0f);
  T_CHECK_NEAR(a.q[1], a.robot.joints[1].q_min, 1e-6f);
  arm_set_joint(&a, 1, 0.4f);
  T_CHECK_NEAR(a.q[1], 0.4f, 1e-6f);

  /* out-of-range index is a no-op returning 0 */
  T_CHECK(arm_set_joint(&a, -1, 0.5f) == 0);
  T_CHECK(arm_set_joint(&a, 6, 0.5f) == 0);

  /* home restores q_home */
  arm_home(&a);
  for (int i = 0; i < 6; i++) T_CHECK_NEAR(a.q[i], a.robot.joints[i].q_home, 1e-6f);

  /* move_joint converges toward target at a bounded rate */
  a.speed = 1.0f; /* 1 rad/s, dt 50 ms -> 0.05 rad/slice */
  a.dt = 0.05;
  arm_set_joint(&a, 2, 0.0f);
  T_CHECK(arm_move_joint(&a, 2, 0.5f) == 1);
  T_CHECK_NEAR(a.q[2], 0.5f, 1e-2f);

  /* move_q reaches a full pose (all joints within tolerance) */
  float target[6] = { 0.2f, -0.3f, 0.4f, 0.1f, -0.2f, 0.3f };
  arm_move_q(&a, target);
  for (int i = 0; i < 6; i++) T_CHECK_NEAR(a.q[i], target[i], 1e-2f);

  /* move_pose reaches a point known to be in the workspace (FK of a pose) */
  float q_true[6] = { 0.5f, 0.8f, 1.2f, 0.6f, -0.4f, 0.9f };
  vec3 goal = fk_end_position(&a.robot, q_true);
  arm_home(&a);
  T_CHECK(arm_move_pose(&a, goal) == 1);
  vec3 ee = arm_ee_position(&a);
  T_CHECK_NEAR(ee.x, goal.x, 1e-2f);
  T_CHECK_NEAR(ee.y, goal.y, 1e-2f);
  T_CHECK_NEAR(ee.z, goal.z, 1e-2f);

  /* move_pose to a plainly unreachable target reports failure */
  arm_home(&a);
  T_CHECK(arm_move_pose(&a, (vec3){ 100.0f, 0.0f, 0.0f }) == 0);

  /* manual stepping: after arming a target, step_once advances one slice */
  arm_home(&a);
  a.speed = 0.5f;
  a.dt = 0.1f;
  a.target[0] = 0.4f;
  double t0 = a.t;
  int moving = arm_step_once(&a);
  T_CHECK(moving == 1);
  T_CHECK_NEAR((float)(a.t - t0), (float)a.dt, 1e-9f);
  /* per-joint delta capped at speed*dt = 0.05 rad */
  T_CHECK_NEAR(a.q[0], 0.05f, 1e-6f);

  /* disabling the sink silences the event stream */
  arm_set_output_enabled(&a, 0);
  int before = g_lines;
  arm_dump(&a);
  T_CHECK(g_lines == before);
}