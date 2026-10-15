/*
** lua_repl.h — single-line Lua REPL evaluator shared by the 3D demo's terminal
** REPL (robot3d) and the headless runner's `-i` interactive mode. Pure Lua-API
** plumbing: no arm / SDL / GL dependency.
*/

#ifndef LUA_REPL_H
#define LUA_REPL_H

#include "lua.h"

/* Evaluate one interactive line against L, printing results to stdout and
** errors to stderr. Returns 0 on success (line executed), 1 if the line was
** blank / a comment (nothing to do), -1 on a Lua error. */
int lua_repl_eval(lua_State *L, const char *line);

#endif /* LUA_REPL_H */