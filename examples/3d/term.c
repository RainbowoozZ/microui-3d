/*
** term.c — live terminal REPL for the 3D demo.
**
** Additive module (see module.h). A reader thread blocks on stdin and pushes
** whole lines into a mutex-guarded ring; term_step() drains the ring on the
** MAIN thread and forwards each line to robot3d_exec(), so the demo's single
** Lua state is only ever touched from the main thread and the render loop never
** blocks on console input.
**
** Use: launch the demo from a terminal, focus the terminal, then type e.g.
**     arm.move_joint(2, 0.9)
**     arm.move_pose(0.5, 0.4, 0.2)
** Each command enqueues a waypoint (the arm binding is non-blocking) and the
** arm in the window animates toward it. Ctrl+Z stops the reader; the demo
** keeps running.
*/

#include "term.h"
#include "app.h"
#include "robot3d.h"

#include <stdio.h>
#include <string.h>
#include <SDL2/SDL.h>
#include <SDL2/SDL_thread.h>

#define LINE_MAX 512
#define RING_MAX 16

static char         s_ring[RING_MAX][LINE_MAX];
static int          s_head = 0, s_tail = 0, s_count = 0;
static SDL_mutex   *s_lock = NULL;
static SDL_Thread  *s_thread = NULL;
static volatile int s_running = 0;

static void ring_push(const char *s) {
  SDL_LockMutex(s_lock);
  if (s_count < RING_MAX) {
    snprintf(s_ring[s_tail], LINE_MAX, "%s", s);
    s_tail = (s_tail + 1) % RING_MAX;
    s_count++;
  }
  SDL_UnlockMutex(s_lock);
}

static int ring_pop(char *out, size_t cap) {
  SDL_LockMutex(s_lock);
  if (s_count == 0) { SDL_UnlockMutex(s_lock); return 0; }
  snprintf(out, cap, "%s", s_ring[s_head]);
  s_head = (s_head + 1) % RING_MAX;
  s_count--;
  SDL_UnlockMutex(s_lock);
  return 1;
}

static int reader_fn(void *ud) {
  (void)ud;
  char line[LINE_MAX];
  while (s_running) {
    if (!fgets(line, sizeof(line), stdin)) break;   /* Ctrl+Z / EOF */
    size_t n = strlen(line);
    while (n > 0 && (line[n - 1] == '\n' || line[n - 1] == '\r')) line[--n] = '\0';
    if (n > 0) ring_push(line);
  }
  return 0;
}

int term_init(App *app) {
  (void)app;
  s_lock = SDL_CreateMutex();
  s_running = 1;
  s_thread = SDL_CreateThread(reader_fn, "term-reader", NULL);
  printf("arm REPL: focus this terminal and type commands, e.g.\n"
         "  arm.move_joint(2, 0.9)\n"
         "  arm.move_pose(0.5, 0.4, 0.2)\n"
         "(Ctrl+Z stops input; the demo keeps running)\n");
  printf("arm> "); fflush(stdout);
  return 0;
}

void term_step(App *app, float dt) {
  (void)app; (void)dt;
  char line[LINE_MAX];
  int handled = 0;
  while (ring_pop(line, sizeof(line))) {
    handled = 1;
    robot3d_exec(line);
  }
  if (handled) { printf("arm> "); fflush(stdout); }
}

void term_shutdown(App *app) {
  (void)app;
  s_running = 0;
  if (s_thread) {
    /* the reader may be blocked in fgets; detach and let process exit reap it */
    SDL_DetachThread(s_thread);
    s_thread = NULL;
  }
  /* s_lock is intentionally not destroyed: the detached reader could still
     re-acquire it in the brief window before process exit. */
}