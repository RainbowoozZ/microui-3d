/*
** test_robot.c — unit tests for the arm data model (robot.h).
*/

#include "test.h"
#include "robot.h"

void test_robot(void) {
  robot_t r;
  robot_canonical_6dof(&r);

  T_CHECK(robot_dof(&r) == 6);

  /* all six joints are revolute */
  int rev = 0;
  for (int i = 0; i < 6; i++) {
    if (r.joints[i].type == JOINT_REVOLUTE) rev++;
  }
  T_CHECK(rev == 6);

  /* home puts every joint exactly on q_home */
  robot_home(&r);
  for (int i = 0; i < 6; i++) T_CHECK_NEAR(r.joints[i].q, r.joints[i].q_home, 1e-6f);

  /* set_joint clamps to limits */
  robot_set_joint(&r, 1, 999.0f);
  T_CHECK_NEAR(r.joints[1].q, r.joints[1].q_max, 1e-6f);
  robot_set_joint(&r, 1, -999.0f);
  T_CHECK_NEAR(r.joints[1].q, r.joints[1].q_min, 1e-6f);
  robot_set_joint(&r, 1, 0.25f);
  T_CHECK_NEAR(r.joints[1].q, 0.25f, 1e-6f);

  /* out-of-range index is ignored */
  robot_set_joint(&r, -1, 0.5f);
  robot_set_joint(&r, 6, 0.5f);
  T_CHECK_NEAR(r.joints[0].q, r.joints[0].q_home, 1e-6f);

  /* set_q writes all joints (homed base) */
  float q[6] = { 0.1f, -0.2f, 0.3f, 0.4f, -0.5f, 0.6f };
  robot_set_q(&r, q);
  float got[6];
  robot_get_q(&r, got);
  for (int i = 0; i < 6; i++) T_CHECK_NEAR(got[i], q[i], 1e-6f);

  /* base joint has parent -1; every other joint points to its predecessor */
  T_CHECK(r.joints[0].parent == -1);
  for (int i = 1; i < 6; i++) T_CHECK(r.joints[i].parent == i - 1);
}