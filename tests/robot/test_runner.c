/*
** test_runner.c — main entry + micro-benchmarks for the robot pure modules.
*/

#include "test.h"
#include "math4.h"
#include "robot.h"
#include "kinematics.h"
#include <time.h>

int t_pass = 0, t_fail = 0;

/* ---- micro-benchmarks (reported on a successful run) ---- */

static void bench_mat4_mul(void) {
  mat4 a, b, out;
  mat4_rotation_z(a, 0.4f);
  mat4_rotation_x(b, -0.3f);
  const int N = 2000000;
  clock_t t0 = clock();
  for (int i = 0; i < N; i++) { mat4_mul(out, a, b); }
  clock_t t1 = clock();
  double s = (double)(t1 - t0) / CLOCKS_PER_SEC;
  if (s > 0) {
    printf("bench mat4_mul   : %d iter, %.3f s, %.2f M ops/s, %.1f ns/op\n",
           N, s, (N / s) / 1e6, s / N * 1e9);
  }
}

static void bench_quat_slerp(void) {
  quat a = quat_from_axis_angle((vec3){0,1,0}, 0.3f);
  quat b = quat_from_axis_angle((vec3){1,0,1}, -1.2f);
  quat out;
  const int N = 1000000;
  volatile float sink = 0;
  clock_t t0 = clock();
  for (int i = 0; i < N; i++) {
    out = quat_slerp(a, b, 0.5f);
    sink += out.w;
  }
  clock_t t1 = clock();
  double s = (double)(t1 - t0) / CLOCKS_PER_SEC;
  if (s > 0) {
    printf("bench quat_slerp : %d iter, %.3f s, %.2f M ops/s, %.1f ns/op\n",
           N, s, (N / s) / 1e6, s / N * 1e9);
  }
  (void) sink;
}

static void bench_fk(void) {
  robot_t r;
  robot_canonical_6dof(&r);
  float q[6] = { 0.2f, -0.4f, 0.6f, 0.8f, -0.3f, 0.5f };
  vec3 p;
  const int N = 1000000;
  volatile float sink = 0;
  clock_t t0 = clock();
  for (int i = 0; i < N; i++) { p = fk_end_position(&r, q); sink += p.x; }
  clock_t t1 = clock();
  double s = (double)(t1 - t0) / CLOCKS_PER_SEC;
  if (s > 0) {
    printf("bench fk_ee      : %d iter, %.3f s, %.2f M ops/s, %.1f ns/op\n",
           N, s, (N / s) / 1e6, s / N * 1e9);
  }
  (void) sink;
}

void bench(void) {
  bench_mat4_mul();
  bench_quat_slerp();
  bench_fk();
}

int main(void) {
  test_math4();
  test_robot();
  test_kinematics();
  test_arm();

  printf("== unit tests: %d passed, %d failed ==\n", t_pass, t_fail);
  bench();
  return t_fail ? 1 : 0;
}