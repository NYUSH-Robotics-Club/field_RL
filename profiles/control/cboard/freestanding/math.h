#ifndef RM_SIM_FREESTANDING_MATH_H
#define RM_SIM_FREESTANDING_MATH_H
/* Only the finite-input math used by the isolated upstream kinematics unit.
   This is a private include directory for the freestanding wasm build. */
#if !defined(__wasm__)
#error "Use the platform math header for native builds"
#endif
#define isfinite(value) __builtin_isfinite(value)
#define fabsf(value) __builtin_fabsf(value)
#define sqrtf(value) __builtin_sqrtf(value)
static inline float fmaxf(float a, float b) { return a > b ? a : b; }
static inline float fminf(float a, float b) { return a < b ? a : b; }
#endif
