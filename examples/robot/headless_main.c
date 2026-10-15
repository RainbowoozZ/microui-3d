/*
** headless_main.c — pure command-line runner for the robot arm.
**
** Loads a Lua script (argv[1], default examples/robot/scripts/demo.lua) that
** drives the arm through the `arm` module. Every command is logged as an input
** line and every resulting state slice is logged with the world coordinates of
** each keypoint (plus motion info, gated by arm.debug). No window / GL / SDL —
** this is the "print output" counterpart to the interactive demo.
**
** Interactive mode: pass `-i` to drop into a live single-line REPL after
** (optionally) running a script, so the arm can be driven one command at a time:
**     robot_headless.exe -i              # REPL only
**     robot_headless.exe -i demo.lua     # run demo.lua, then REPL
*/

#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include "lua.h"
#include "lauxlib.h"
#include "lualib.h"
#include "arm.h"
#include "lua_bind.h"
#include "lua_repl.h"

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
  int interactive = 0;
  const char *script = NULL;
  for (int i = 1; i < argc; i++) {
    if (strcmp(argv[i], "-i") == 0) interactive = 1;
    else if (!script) script = argv[i];
  }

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

  int status = 0;
  if (script || !interactive) {
    /* a script was named, or we're in plain (non-interactive) mode: run it */
    const char *s = script ? script : "examples/robot/scripts/demo.lua";
    if (luaL_dofile(L, s) != LUA_OK) {
      fprintf(stderr, "headless: lua error: %s\n", lua_tostring(L, -1));
      lua_pop(L, 1);
      status = 1;
    }
  }

  if (interactive && status == 0) {
    char line[512];
    printf("robot arm interactive REPL — type `arm.<cmd>`, Ctrl+Z to quit.\n");
    if (script) printf("(ran %s first)\n", script);
    for (;;) {
      printf("arm> "); fflush(stdout);
      if (!fgets(line, sizeof(line), stdin)) break;
      lua_repl_eval(L, line);
    }
    printf("\n");
  }

  lua_close(L);
  return status;
}