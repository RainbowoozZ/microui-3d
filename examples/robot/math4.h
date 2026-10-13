/*
** math4.h — pure 3D math for the robot arm (no SDL/GL/Windows, no Lua).
**
** Column-major, right-handed, matching OpenGL conventions:
**   * vec3  — a 3-vector
**   * mat4  — float[16], column-major; element (row r, col c) is m[c*4 + r]
**   * quat  — unit quaternion (x,y,z,w), represents a 3D rotation
**
** Everything here is a pure function over POD types so it can be unit-tested
** and benchmarked like the existing math3d module.
*/

#ifndef MATH4_H
#define MATH4_H

typedef struct { float x, y, z; } vec3;

typedef float mat4[16];

typedef struct { float x, y, z, w; } quat;

/* ---- vec3 ---- */
vec3  vec3_add(vec3 a, vec3 b);
vec3  vec3_sub(vec3 a, vec3 b);
vec3  vec3_scale(vec3 a, float s);
float vec3_dot(vec3 a, vec3 b);
vec3  vec3_cross(vec3 a, vec3 b);
float vec3_len(vec3 a);
vec3  vec3_norm(vec3 a);

/* ---- mat4 constructors (set m to a transform, column-major) ---- */
void mat4_identity(mat4 m);
void mat4_translation(mat4 m, float x, float y, float z);
void mat4_rotation_x(mat4 m, float rad);
void mat4_rotation_y(mat4 m, float rad);
void mat4_rotation_z(mat4 m, float rad);
void mat4_axis_angle(mat4 m, vec3 axis, float angle); /* axis must be unit */

/* ---- mat4 ops ---- */
void mat4_mul(mat4 out, const mat4 a, const mat4 b);       /* out = a * b    */
void mat4_inverse(mat4 out, const mat4 m);                 /* affine inverse */
void mat4_transform_pt(vec3 *out, const mat4 m, vec3 p);   /* point (w=1)    */
void mat4_transform_dir(vec3 *out, const mat4 m, vec3 d);  /* direction (w=0)*/

/* ---- quat ---- */
quat  quat_identity(void);
quat  quat_from_axis_angle(vec3 axis, float angle);
quat  quat_mul(quat a, quat b);
quat  quat_norm(quat q);
quat  quat_conj(quat q);
quat  quat_slerp(quat a, quat b, float t);                 /* t in [0,1]     */
void  quat_to_mat4(mat4 m, quat q);
quat  quat_from_mat4(const mat4 m);

#endif /* MATH4_H */