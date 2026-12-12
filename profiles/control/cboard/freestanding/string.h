#ifndef RM_SIM_FREESTANDING_STRING_H
#define RM_SIM_FREESTANDING_STRING_H
#if !defined(__wasm__)
#error "Use the platform string header for native builds"
#endif
#include <stddef.h>
/* No libc or WASI. The source unit only uses memset on small structs. */
static inline void *sim_fill(void *dst, int value, size_t n) {
    volatile unsigned char *p = (volatile unsigned char *)dst;
    while (n--) *p++ = (unsigned char)value;
    return dst;
}
#define memset(dst, value, n) sim_fill(dst, value, n)
#endif
