/*
** robot3d.c — Lua-driven 6-DOF robot arm rendered into the 3D demo scene.
**
** Additive module (see module.h): one file + one g_modules[] row + the robot
** core + embedded Lua link inputs, all wired in scripts/build.py. No existing
** 3D module is touched.
**
** Model:
**   * Owns an arm_t (examples/robot) plus a small NON-BLOCKING Lua `arm`
**     module. Unlike the headless runner's binding, no command drains the arm
**     to convergence inside a single call; instead each command enqueues a
**     joint-space waypoint that the module plays back across many frames.
**   * The Lua script (default examples/robot/scripts/demo3d.lua, override via
**     env MICROUI_ROBOT_LUA) runs ONCE at init. move_pose() IK is solved at
**     enqueue time and stored as a joint pose, so no IK runs per-frame.
**   * robot3d_step() plays the waypoint loop: apply the pose target, advance
**     the arm one real-time slice per frame (arm_step_once), dwell, advance.
**   * robot3d_render() draws the arm skeleton from fk_keypoints, converting
**     the arm's Z-up base frame to the demo's Y-up world (r2w = (x, z, -y)).
*/

#include "robot3d.h"
#include "app.h"
#include "eventlog.h"

#include "math4.h"
#include "robot.h"
#include "kinematics.h"
#include "arm.h"

#include "lua.h"
#include "lauxlib.h"
#include "lualib.h"
#include "lua_repl.h"

#include <stdlib.h>
#include <string.h>
#include <SDL2/SDL_opengl.h>

/* ---- coordinate frames -----------------------------------------------------
** The arm's DH math is Z-up; the demo's world is Y-up. r2w maps robot +Z (up)
** to demo +Y (up), robot +X to demo +X, robot +Y to demo -Z. w2r is its inverse:
** it turns a Y-up world target back into the arm's base frame before IK.
*/
static vec3 r2w(vec3 r) { vec3 w = { r.x, r.z, -r.y }; return w; }
static vec3 w2r(vec3 w) { vec3 r = { w.x, -w.z, w.y }; return r; }

/* ---- per-module state (static, see module.h) ---- */

static robot_t    s_robot;
static arm_t      s_arm;
static int        s_ready = 0;    /* init completed (even with no script) */
static float      s_home[ROBOT_MAX_JOINTS];
static float      s_cur[ROBOT_MAX_JOINTS];   /* most recent enqueued target pose */

#define MAX_WP 64
typedef struct { float q[ROBOT_MAX_JOINTS]; float hold; } wp_t;
static wp_t       s_wp[MAX_WP];
static int        s_nwp = 0;
static int        s_idx = 0;      /* next waypoint to play */
static int        s_applied = -1; /* waypoint whose target is currently applied */
static float      s_hold_left = 0.0f;
static float      s_hold_default = 0.4f;   /* dwell after each waypoint */
static int        s_debug = 0;
static lua_State *s_L = NULL;

/* ---- non-blocking target helpers (reuse arm_t's public fields) ---- */

static float clamp_joint(const arm_t *a, int i, float v) {
  const joint_t *j = &a->robot.joints[i];
  if (j->type == JOINT_FIXED) return j->theta;
  if (v < j->q_min) v = j->q_min;
  if (v > j->q_max) v = j->q_max;
  return v;
}

static void target_q(arm_t *a, const float q[]) {
  for (int i = 0; i < a->n; i++) a->target[i] = clamp_joint(a, i, q[i]);
}

static void capture_cur(arm_t *a) { arm_get_q(a, s_cur); }

/* ---- waypoint queue ---- */

static void wp_push(const float q[], float hold) {
  if (s_nwp >= MAX_WP) {
    if (s_debug) evlog_push_at(arm_time(&s_arm), "robot3d: waypoint queue full");
    return;
  }
  memcpy(s_wp[s_nwp].q, q, sizeof(float) * (size_t)s_arm.n);
  s_wp[s_nwp].hold = hold;
  s_nwp++;
}

/* add extra dwell to the waypoint just pushed, i.e. "pause after the move" */
static void wp_wait(float t) { if (s_nwp > 0) s_wp[s_nwp - 1].hold += t; }

/* ---- Lua binding (`arm`, 1-based joints, non-blocking) ---- */

static int l_home(lua_State *L) {
  (void)L;
  wp_push(s_home, s_hold_default);
  memcpy(s_cur, s_home, sizeof(float) * (size_t)s_arm.n);
  return 0;
}

static int l_move_joint(lua_State *L) {
  int i = (int)luaL_checkinteger(L, 1) - 1;
  float v = (float)luaL_checknumber(L, 2);
  if (i < 0 || i >= s_arm.n) luaL_error(L, "joint index out of range: %d", i + 1);
  s_cur[i] = clamp_joint(&s_arm, i, v);
  wp_push(s_cur, s_hold_default);
  return 0;
}

static int l_move_q(lua_State *L) {
  luaL_checktype(L, 1, LUA_TTABLE);
  float q[ROBOT_MAX_JOINTS];
  for (int i = 0; i < s_arm.n; i++) {
    lua_geti(L, 1, i + 1);
    q[i] = (float)luaL_checknumber(L, -1);
    lua_pop(L, 1);
  }
  for (int i = 0; i < s_arm.n; i++) q[i] = clamp_joint(&s_arm, i, q[i]);
  wp_push(q, s_hold_default);
  memcpy(s_cur, q, sizeof(float) * (size_t)s_arm.n);
  return 0;
}

static int l_move_pose(lua_State *L) {
  vec3 wt = { (float)luaL_checknumber(L, 1),
              (float)luaL_checknumber(L, 2),
              (float)luaL_checknumber(L, 3) };
  vec3 rt = w2r(wt);
  float q0[ROBOT_MAX_JOINTS], q_out[ROBOT_MAX_JOINTS], err;
  memcpy(q0, s_cur, sizeof(float) * (size_t)s_arm.n);
  int ok = ik_solve_position(&s_arm.robot, q0, rt, 200, 1e-3f, q_out, &err);
  if (!ok) {
    if (s_debug) evlog_push_at(arm_time(&s_arm),
        "robot3d: IK unreachable (%.2f,%.2f,%.2f) r=%.3f",
        (double)wt.x, (double)wt.y, (double)wt.z, (double)err);
    lua_pushboolean(L, 0);
    return 1;
  }
  for (int i = 0; i < s_arm.n; i++) q_out[i] = clamp_joint(&s_arm, i, q_out[i]);
  wp_push(q_out, s_hold_default);
  memcpy(s_cur, q_out, sizeof(float) * (size_t)s_arm.n);
  lua_pushboolean(L, 1);
  return 1;
}

static int l_wait(lua_State *L) {
  wp_wait((float)luaL_checknumber(L, 1));
  return 0;
}

static int l_hold(lua_State *L) {
  s_hold_default = (float)luaL_checknumber(L, 1);
  if (s_hold_default < 0.0f) s_hold_default = 0.0f;
  return 0;
}

static int l_speed(lua_State *L) {
  s_arm.speed = (float)luaL_checknumber(L, 1);
  return 0;
}

static int l_debug(lua_State *L) {
  s_debug = lua_toboolean(L, 1) != 0;
  return 0;
}

static int l_time(lua_State *L) {
  lua_pushnumber(L, arm_time(&s_arm));
  return 1;
}

/* instant snap (teleport) — updates the "current" pose for later moves */
static int l_set_joint(lua_State *L) {
  int i = (int)luaL_checkinteger(L, 1) - 1;
  float v = (float)luaL_checknumber(L, 2);
  if (i < 0 || i >= s_arm.n) luaL_error(L, "joint index out of range: %d", i + 1);
  arm_set_joint(&s_arm, i, v);
  capture_cur(&s_arm);
  return 0;
}

static int l_set_q(lua_State *L) {
  luaL_checktype(L, 1, LUA_TTABLE);
  float q[ROBOT_MAX_JOINTS];
  for (int i = 0; i < s_arm.n; i++) {
    lua_geti(L, 1, i + 1);
    q[i] = (float)luaL_checknumber(L, -1);
    lua_pop(L, 1);
  }
  arm_set_q(&s_arm, q);
  capture_cur(&s_arm);
  return 0;
}

static int l_pose(lua_State *L) {
  vec3 w = r2w(arm_ee_position(&s_arm));
  lua_pushnumber(L, (lua_Number)w.x);
  lua_pushnumber(L, (lua_Number)w.y);
  lua_pushnumber(L, (lua_Number)w.z);
  return 3;
}

static int l_q(lua_State *L) {
  lua_createtable(L, s_arm.n, 0);
  for (int i = 0; i < s_arm.n; i++) {
    lua_pushnumber(L, (lua_Number)s_arm.q[i]);
    lua_seti(L, -2, i + 1);
  }
  return 1;
}

static int l_where(lua_State *L) {
  (void)L;
  vec3 w = r2w(arm_ee_position(&s_arm));
  evlog_push_at(arm_time(&s_arm), "robot3d: ee=(%.2f,%.2f,%.2f) t=%.2f",
                (double)w.x, (double)w.y, (double)w.z, arm_time(&s_arm));
  return 0;
}

/* per-frame timely stepping: manual step()/dt() are no-ops for compatibility
** with the headless script surface, but the 3D loop drives the arm itself. */
static int l_dt(lua_State *L)  { (void)L; return 0; }
static int l_step(lua_State *L) { lua_pushboolean(L, s_ready && s_nwp > 0); return 1; }

static const luaL_Reg arm3d[] = {
  { "debug",      l_debug },
  { "speed",      l_speed },
  { "dt",         l_dt },
  { "hold",       l_hold },
  { "time",       l_time },
  { "home",       l_home },
  { "set_joint",  l_set_joint },
  { "set_q",      l_set_q },
  { "move_joint", l_move_joint },
  { "move_q",     l_move_q },
  { "move_pose",  l_move_pose },
  { "step",       l_step },
  { "wait",       l_wait },
  { "where",      l_where },
  { "pose",       l_pose },
  { "q",          l_q },
  { NULL, NULL },
};

static int luaopen_arm3d(lua_State *L) { luaL_newlib(L, arm3d); return 1; }

/* ---- Module lifecycle ---- */

static const char *default_script(void) {
  const char *s = getenv("MICROUI_ROBOT_LUA");
  return (s && *s) ? s : "examples/robot/scripts/demo3d.lua";
}

int robot3d_init(App *app) {
  (void)app;
  robot_canonical_6dof(&s_robot);
  arm_init(&s_arm, &s_robot);
  arm_set_output_enabled(&s_arm, 0);   /* no per-slice text spam in the 3D loop */

  arm_get_q(&s_arm, s_home);
  memcpy(s_cur, s_home, sizeof(float) * (size_t)s_arm.n);
  s_nwp = 0; s_idx = 0; s_applied = -1; s_hold_left = 0.0f; s_debug = 0;

  s_L = luaL_newstate();
  if (!s_L) {
    evlog_push_at(0.0, "robot3d: out of memory creating Lua state");
    s_ready = 1;
    return 0;
  }
  luaL_openlibs(s_L);
  luaL_requiref(s_L, "arm", luaopen_arm3d, 1);
  lua_pop(s_L, 1);

  const char *script = default_script();
  if (luaL_dofile(s_L, script) != LUA_OK) {
    const char *err = lua_tostring(s_L, -1);
    evlog_push_at(0.0, "robot3d: cannot load %s (%s)", script, err ? err : "?");
    s_nwp = 0;   /* idle at home pose */
  } else {
    evlog_push_at(0.0, "robot3d: loaded %s -> %d waypoints", script, s_nwp);
  }
  s_ready = 1;
  return 0;
}

void robot3d_step(App *app, float dt) {
  (void)app;
  if (!s_ready || s_nwp == 0) return;

  if (s_idx >= s_nwp) s_idx = 0;               /* loop the waypoint list */

  if (s_idx != s_applied) {                    /* apply this waypoint once */
    target_q(&s_arm, s_wp[s_idx].q);
    s_applied = s_idx;
    s_hold_left = s_wp[s_idx].hold;
    if (s_debug) evlog_push_at(arm_time(&s_arm), "robot3d: wp %d/%d", s_idx + 1, s_nwp);
  }

  s_arm.dt = dt;                              /* one real-time slice per frame */
  int moving = arm_step_once(&s_arm);

  if (!moving) {                              /* settled -> dwell -> next */
    s_hold_left -= dt;
    if (s_hold_left <= 0.0f) s_idx++;
  }
}

void robot3d_shutdown(App *app) {
  (void)app;
  if (s_L) { lua_close(s_L); s_L = NULL; }
}

/* ---- live REPL hook (driven by term.c) ---- */
/* robot3d owns the Lua state; term.c only feeds text in. Evaluate one line
** as a full REPL statement/expression and print the outcome. */

int robot3d_exec(const char *code) {
  if (!s_L || !s_ready) { return -1; }
  return lua_repl_eval(s_L, code);
}

/* ---- rendering ---- */

static void gl_v(vec3 p) { glVertex3f(p.x, p.y, p.z); }

static void draw_box(vec3 c, float h, float r, float g, float b) {
  glColor3f(r, g, b);
  glBegin(GL_QUADS);
  vec3 v[8] = {
    { c.x - h, c.y - h, c.z - h }, { c.x + h, c.y - h, c.z - h },
    { c.x + h, c.y + h, c.z - h }, { c.x - h, c.y + h, c.z - h },
    { c.x - h, c.y - h, c.z + h }, { c.x + h, c.y - h, c.z + h },
    { c.x + h, c.y + h, c.z + h }, { c.x - h, c.y + h, c.z + h },
  };
  gl_v(v[0]); gl_v(v[1]); gl_v(v[2]); gl_v(v[3]);  /* z-h */
  gl_v(v[4]); gl_v(v[7]); gl_v(v[6]); gl_v(v[5]);  /* z+h */
  gl_v(v[1]); gl_v(v[5]); gl_v(v[6]); gl_v(v[2]);  /* +x */
  gl_v(v[3]); gl_v(v[7]); gl_v(v[4]); gl_v(v[0]);  /* -x */
  gl_v(v[2]); gl_v(v[6]); gl_v(v[7]); gl_v(v[3]);  /* +y */
  gl_v(v[0]); gl_v(v[4]); gl_v(v[5]); gl_v(v[1]);  /* -y */
  glEnd();
}

static void draw_arm(void) {
  vec3 kp[ROBOT_MAX_JOINTS + 1];
  fk_keypoints(&s_arm.robot, s_arm.q, kp);

  draw_box((vec3){ 0, 0, 0 }, 0.16f, 0.30f, 0.33f, 0.52f);   /* pedestal */

  glLineWidth(6.0f);
  glBegin(GL_LINES);
  glColor3f(0.62f, 0.68f, 0.80f);
  for (int i = 0; i < s_arm.n; i++) {
    vec3 a = r2w(kp[i]), b = r2w(kp[i + 1]);
    gl_v(a); gl_v(b);
  }
  glEnd();

  for (int i = 0; i <= s_arm.n; i++) {
    vec3 p = r2w(kp[i]);
    if (i == s_arm.n) draw_box(p, 0.05f, 0.95f, 0.78f, 0.20f);  /* end effector */
    else              draw_box(p, 0.035f, 0.85f, 0.82f, 0.30f); /* joints */
  }
}

void robot3d_render(App *app) {
  (void)app;
  if (!s_ready) return;
  glDisable(GL_TEXTURE_2D);
  glEnable(GL_DEPTH_TEST);
  /* modelview is already the camera view left by scene_render */
  draw_arm();
  glDisable(GL_DEPTH_TEST);
}