/*
** lua_bind.c — the `arm` module for Lua 5.4. See lua_bind.h.
**
** Joint indices are 1-based on the Lua side (arm.set_joint(2, ...) targets the
** second joint) and translated to the C arm's 0-based world here.
*/

#include "lua_bind.h"
#include "lauxlib.h"
#include "lualib.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

static arm_t *g_arm; /* bound by lua_bind_set_arm() */

#define GET_ARM() (g_arm)

/* format a command string and pass it to the arm as an "input" log line */
static void log_input(arm_t *a, const char *fmt, ...) {
  char buf[256];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof buf, fmt, ap);
  va_end(ap);
  arm_log_input(a, buf);
}

/* read a Lua table {q1, ..., qn} into q[] (1-based -> 0-based) */
static void read_q_table(lua_State *L, int idx, float q[], int n) {
  for (int i = 0; i < n; i++) {
    lua_geti(L, idx, i + 1);
    q[i] = (float)luaL_checknumber(L, -1);
    lua_pop(L, 1);
  }
}

static int l_debug(lua_State *L) {
  arm_t *a = GET_ARM();
  int on = lua_toboolean(L, 1) != 0;
  a->debug = on;
  log_input(a, "arm.debug(%d)", on);
  return 0;
}

static int l_speed(lua_State *L) {
  arm_t *a = GET_ARM();
  float v = (float)luaL_checknumber(L, 1);
  a->speed = v;
  log_input(a, "arm.speed(%g)", (double)v);
  return 0;
}

static int l_dt(lua_State *L) {
  arm_t *a = GET_ARM();
  double d = luaL_checknumber(L, 1);
  a->dt = d;
  log_input(a, "arm.dt(%g)", d);
  return 0;
}

static int l_time(lua_State *L) {
  lua_pushnumber(L, arm_time(GET_ARM()));
  return 1;
}

static int l_home(lua_State *L) {
  (void)L;
  arm_t *a = GET_ARM();
  log_input(a, "arm.home()");
  arm_home(a);
  return 0;
}

static int l_set_joint(lua_State *L) {
  arm_t *a = GET_ARM();
  int i = (int)luaL_checkinteger(L, 1) - 1; /* Lua 1-based -> C 0-based */
  float v = (float)luaL_checknumber(L, 2);
  log_input(a, "arm.set_joint(%d, %g)", i + 1, (double)v);
  if (!arm_set_joint(a, i, v)) luaL_error(L, "joint index out of range: %d", i + 1);
  return 0;
}

static int l_set_q(lua_State *L) {
  arm_t *a = GET_ARM();
  luaL_checktype(L, 1, LUA_TTABLE);
  float q[ROBOT_MAX_JOINTS];
  read_q_table(L, 1, q, a->n);
  log_input(a, "arm.set_q({...})");
  arm_set_q(a, q);
  return 0;
}

static int l_move_joint(lua_State *L) {
  arm_t *a = GET_ARM();
  int i = (int)luaL_checkinteger(L, 1) - 1;
  float v = (float)luaL_checknumber(L, 2);
  log_input(a, "arm.move_joint(%d, %g)", i + 1, (double)v);
  arm_move_joint(a, i, v);
  return 0;
}

static int l_move_q(lua_State *L) {
  arm_t *a = GET_ARM();
  luaL_checktype(L, 1, LUA_TTABLE);
  float q[ROBOT_MAX_JOINTS];
  read_q_table(L, 1, q, a->n);
  log_input(a, "arm.move_q({...})");
  arm_move_q(a, q);
  return 0;
}

static int l_move_pose(lua_State *L) {
  arm_t *a = GET_ARM();
  vec3 t = { (float)luaL_checknumber(L, 1),
             (float)luaL_checknumber(L, 2),
             (float)luaL_checknumber(L, 3) };
  log_input(a, "arm.move_pose(%g, %g, %g)", (double)t.x, (double)t.y, (double)t.z);
  lua_pushboolean(L, arm_move_pose(a, t));
  return 1;
}

static int l_step(lua_State *L) {
  arm_t *a = GET_ARM();
  lua_pushboolean(L, arm_step_once(a));
  return 1;
}

static int l_where(lua_State *L) {
  (void)L;
  arm_t *a = GET_ARM();
  log_input(a, "arm.where()");
  arm_dump(a);
  return 0;
}

static int l_pose(lua_State *L) {
  vec3 p = arm_ee_position(GET_ARM());
  lua_pushnumber(L, (lua_Number)p.x);
  lua_pushnumber(L, (lua_Number)p.y);
  lua_pushnumber(L, (lua_Number)p.z);
  return 3;
}

static int l_get_q(lua_State *L) {
  arm_t *a = GET_ARM();
  lua_createtable(L, a->n, 0);
  for (int i = 0; i < a->n; i++) {
    lua_pushnumber(L, (lua_Number)a->q[i]);
    lua_seti(L, -2, i + 1);
  }
  return 1;
}

static const luaL_Reg armlib[] = {
  { "debug",      l_debug      },
  { "speed",      l_speed      },
  { "dt",         l_dt         },
  { "time",       l_time       },
  { "home",       l_home       },
  { "set_joint",  l_set_joint  },
  { "set_q",      l_set_q      },
  { "move_joint", l_move_joint },
  { "move_q",     l_move_q     },
  { "move_pose",  l_move_pose  },
  { "step",       l_step       },
  { "where",      l_where      },
  { "pose",       l_pose       },
  { "q",          l_get_q      },
  { NULL, NULL },
};

void lua_bind_set_arm(lua_State *L, arm_t *arm) {
  (void)L;
  g_arm = arm;
}

int luaopen_arm(lua_State *L) {
  luaL_newlib(L, armlib);
  return 1;
}