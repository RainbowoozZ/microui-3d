/*
** test.h — dependency-free unit-test harness for the robot pure modules
** (math4, robot, kinematics). No IO / Lua headers here; the modules are
** compiled straight into the test binary so logic can be verified headless.
*/

#ifndef TEST_H
#define TEST_H

#include <stdio.h>
#include <string.h>
#include <math.h>

extern int t_pass, t_fail;

#define T_CHECK(cond) \
  do { if (cond) { t_pass++; } \
       else { t_fail++; \
              fprintf(stderr, "FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); } \
  } while (0)

static inline int t_near(float a, float b, float eps) { return fabsf(a - b) <= eps; }
#define T_CHECK_NEAR(a, b, eps) T_CHECK(t_near((float)(a), (float)(b), (float)(eps)))

void test_math4(void);
void test_robot(void);
void test_kinematics(void);
void test_arm(void);
void bench(void);

#endif /* TEST_H */