/*
** robot.h — the arm's data model (a serial chain of joints, classical DH).
**
** Pure data + trivial accessors; the math lives in kinematics.h. Each joint is
** described by 4 classical Denavit–Hartenberg parameters (a, alpha, d, theta)
** plus a joint "variable" q: for a revolute joint q *is* theta; for a
** prismatic joint q *is* d; for a fixed joint q is unused.
*/

#ifndef ROBOT_H
#define ROBOT_H

/* Compile-time cap on the joint count the stack-based code paths support.
   Real serial arms are < 10 joints; 32 leaves generous headroom. */
#define ROBOT_MAX_JOINTS 32

typedef enum { JOINT_FIXED = 0, JOINT_REVOLUTE, JOINT_PRISMATIC } joint_type;

typedef struct {
    const char *name;
    int         parent;                 /* index of parent joint, -1 = base */
    joint_type  type;
    float       a, alpha, d, theta;     /* DH geometry (rad for alpha/theta) */
    float       q;                      /* current variable value */
    float       q_home;                 /* home value */
    float       q_min, q_max;           /* limits on q */
} joint_t;

typedef struct {
    int      n;
    joint_t *joints;
} robot_t;

int  robot_dof(const robot_t *r);
void robot_get_q(const robot_t *r, float q[]);      /* q[] has room for n */
void robot_set_q(robot_t *r, const float q[]);      /* clamped to limits   */
void robot_set_joint(robot_t *r, int i, float val); /* clamped             */
void robot_home(robot_t *r);

/* A canonical 6-DOF anthropomorphic arm (static DH table, no allocation). */
void robot_canonical_6dof(robot_t *r);

#endif /* ROBOT_H */