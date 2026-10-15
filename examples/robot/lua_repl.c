/*
** lua_repl.c — single-line Lua REPL evaluator.
**
** Per line: strip whitespace, skip empties / `--` comments, then try the line
** as an expression (`return <line>`): if it compiles, run it and print any
** results. Otherwise compile it as a statement and run that. Results print via
** luaL_tolstring; errors go to stderr prefixed "lua:".
*/

#include "lua_repl.h"
#include "lauxlib.h"

#include <stdio.h>
#include <string.h>

static int print_results(lua_State *L) {
  int n = lua_gettop(L), printed = 0;
  for (int i = 1; i <= n; i++) {
    if (lua_isnoneornil(L, i)) continue;
    const char *t = luaL_tolstring(L, i, NULL);
    if (printed) fputc(' ', stdout);
    fputs(t ? t : "?", stdout);
    printed = 1;
    lua_pop(L, 1);   /* pop the tostring result */
  }
  if (printed) fputc('\n', stdout);
  lua_settop(L, 0);
  return 0;
}

int lua_repl_eval(lua_State *L, const char *line) {
  if (!L || !line) return -1;

  const char *s = line;
  while (*s == ' ' || *s == '\t' || *s == '\r' || *s == '\n') s++;
  if (!*s) return 1;                          /* blank */
  if (s[0] == '-' && s[1] == '-') return 1;   /* comment */

  size_t n = strlen(s);
  while (n > 0 && (s[n - 1] == '\n' || s[n - 1] == '\r')) n--;

  /* try `return <line>` first: expressions print their value */
  char expr[512];
  if (n > 0 && n + 8 < sizeof(expr)) {
    memcpy(expr, "return ", 7);
    memcpy(expr + 7, s, n);
    expr[7 + n] = '\0';
    if (luaL_loadstring(L, expr) == LUA_OK) {
      if (lua_pcall(L, 0, LUA_MULTRET, 0) == LUA_OK) return print_results(L);
      fprintf(stderr, "lua: %s\n", lua_tostring(L, -1));
      lua_pop(L, 1);
      return -1;
    }
    lua_pop(L, 1);   /* discard syntax error from the expression attempt */
  }

  /* otherwise run the line as a statement chunk */
  if (luaL_loadstring(L, s) != LUA_OK) {
    fprintf(stderr, "lua: %s\n", lua_tostring(L, -1));
    lua_pop(L, 1);
    return -1;
  }
  if (lua_pcall(L, 0, LUA_MULTRET, 0) != LUA_OK) {
    fprintf(stderr, "lua: %s\n", lua_tostring(L, -1));
    lua_pop(L, 1);
    return -1;
  }
  return print_results(L);
}