/*
** headless_main.c — pure command-line runner for the robot arm.
**
** Loads a Lua script (argv[1], default examples/robot/scripts/demo.lua) that
** drives the arm through the `arm` module. Every command is logged as an input
** line and every resulting state slice is logged with the world coordinates of
** each keypoint (plus motion info, gated by arm.debug). No window / GL / SDL —
** this is the "print output" counterpart to the interactive demo.
*/

#include <stdio.h>
#include <stdarg.h>
#include "lua.h"
#include "lauxlib.h"
#include "lualib.h"
#include "arm.h"
#include "lua_bind.h"

static arm_t g_arm;

/* the arm's output sink: one formatted line -> stdout */
static void print_sink(void *ud, const char *fmt, ...) {
  (void)ud;
  va_list ap;
  va_start(ap, fmt);
  vfprintf(stdout, fmt, ap);
  va_end(ap);
  fputc('\n', stdout);
}

int main(int argc, char **argv) {
  const char *script = (argc > 1) ? argv[1] : "examples/robot/scripts/demo.lua";

  robot_t robot;
  robot_canonical_6dof(&robot);
  arm_init(&g_arm, &robot);
  arm_set_output(&g_arm, print_sink, NULL);

  lua_State *L = luaL_newstate();
  if (!L) { fprintf(stderr, "headless: failed to create Lua state\n"); return 1; }
  luaL_openlibs(L);

  lua_bind_set_arm(L, &g_arm);
  luaL_requiref(L, "arm", luaopen_arm, 1);
  lua_pop(L, 1); /* pop the module table off the stack */

  if (luaL_dofile(L, script) != LUA_OK) {
    fprintf(stderr, "headless: lua error: %s\n", lua_tostring(L, -1));
    lua_pop(L, 1);
    lua_close(L);
    return 1;
  }

  lua_close(L);
  return 0;
}