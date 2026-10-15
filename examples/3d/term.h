/*
** term.h — live terminal REPL module for the 3D demo. See term.c.
** Additive Module: one file + one g_modules[] row (no extra link libs).
*/

#ifndef TERM_H
#define TERM_H

#include "app.h"

int  term_init(App *app);
void term_step(App *app, float dt);
void term_shutdown(App *app);

#endif /* TERM_H */