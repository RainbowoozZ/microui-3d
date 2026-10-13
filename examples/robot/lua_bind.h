/*
** lua_bind.h — exposes a headless arm_t to a Lua 5.4 script as the `arm`
** module. Load once with lua_bind_set_arm(), then require it into a state with
** luaopen_arm() so `arm.home()`, `arm.move_pose(...)`, etc. drive the arm and
** emit its event log through the arm's output sink.
*/

#ifndef LUA_BIND_H
#define LUA_BIND_H

#include "arm.h"
#include "lua.h"

/* remember which arm the next luaopen_arm() should bind (single-arm model) */
void lua_bind_set_arm(lua_State *L, arm_t *arm);

/* luaL_requiref open function: pushes the `arm` module table on the stack */
int luaopen_arm(lua_State *L);

#endif /* LUA_BIND_H */