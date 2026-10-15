/*
** robot3d.h — Lua-driven 6-DOF robot arm animation module for the 3D demo.
** See robot3d.c. Additive Module: one file + one g_modules[] row + link libs.
*/

#ifndef ROBOT3D_H
#define ROBOT3D_H

#include "app.h"

int  robot3d_init(App *app);
void robot3d_step(App *app, float dt);
void robot3d_render(App *app);
void robot3d_shutdown(App *app);

/* evaluate one interactive terminal line against the module's Lua state;
** see term.c and examples/robot/lua_repl.h. Returns 0 / 1 / -1 as per
** lua_repl_eval. */
int  robot3d_exec(const char *code);

#endif /* ROBOT3D_H */