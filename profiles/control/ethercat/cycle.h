#ifndef RM_SIM_OFFLINE_CYCLE_H
#define RM_SIM_OFFLINE_CYCLE_H

/* Pure in-memory mobility interface. These are host-side values, not a
   process-image layout. This file contains no device, bus or OS calls. */
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum { RM_PERIOD_US = 2000, RM_FRAME_US = 120000 };
typedef enum {
    RM_OK = 0, RM_BRAKE = 1, RM_HELD = 2, RM_BAD_INPUT = 3,
    RM_STALE = 4, RM_ORDER = 5, RM_LATE = 6, RM_BAD_OUTPUT = 7
} RMStatus;

typedef struct {
    uint32_t sequence, age_us;
    float forward, left, ccw;     /* Operator intent, each in [-1, 1]. */
    float speed, yaw_rate;        /* m/s (magnitude), rad/s (signed). */
    unsigned boost, brake, valid;
} RMSample;

typedef struct {
    float forward, left, ccw;     /* m/s, m/s, rad/s. */
    unsigned valid;
} RMVelocity;

typedef struct {
    uint32_t tick;
    float dt;
    const RMSample *sample;       /* Valid only during the callback. */
    RMVelocity previous;
} RMCycle;

typedef void (*RMMotionFn)(void *context, const RMCycle *cycle, RMVelocity *out);

typedef struct {
    uint32_t last_sequence, ticks, remainder_us;
    unsigned seen;
    RMStatus status;
    RMVelocity command;
} RMClock;

static inline RMStatus rm_offline_clear(RMClock *c, RMStatus status) {
    const RMVelocity zero = {0,0,0,0};
    c->command = zero;
    c->remainder_us = 0;
    c->status = status;
    return status;
}

static inline int rm_axis_valid(float v) { return v >= -1.f && v <= 1.f; }

/* Accept one sample and advance by integer microseconds. All substeps
   in one call use the same feedback; no interpolation or hardware timing. */
static inline RMStatus rm_offline_advance(RMClock *c, uint32_t elapsed_us,
                                         const RMSample *in, RMMotionFn motion,
                                         void *context) {
    if (!c) return RM_BAD_INPUT;
    if (!in || !motion) return rm_offline_clear(c, RM_BAD_INPUT);
    const uint32_t gap = in->sequence - c->last_sequence;
    if (c->seen && (!gap || gap > 0x7fffffffu)) return rm_offline_clear(c, RM_ORDER);
    c->seen = 1;
    c->last_sequence = in->sequence;
    if (!elapsed_us || elapsed_us > RM_FRAME_US) return rm_offline_clear(c, RM_LATE);
    if (in->valid != 1 || in->age_us > RM_FRAME_US) return rm_offline_clear(c, RM_STALE);
    if (!rm_axis_valid(in->forward) || !rm_axis_valid(in->left) || !rm_axis_valid(in->ccw) ||
        !__builtin_isfinite(in->speed) || in->speed < 0 || !__builtin_isfinite(in->yaw_rate) ||
        in->boost > 1 || in->brake > 1) return rm_offline_clear(c, RM_BAD_INPUT);
    const uint32_t time_us = elapsed_us + c->remainder_us;
    const uint32_t count = time_us / RM_PERIOD_US;
    c->remainder_us = time_us % RM_PERIOD_US;
    if (in->brake) {
        const RMVelocity zero = {0,0,0,1};
        c->command = zero;
        c->ticks += count;
        return c->status = RM_BRAKE;
    }
    if (!count) return c->status = RM_HELD;
    for (uint32_t i=0; i<count; ++i) {
        const RMCycle cycle = {++c->ticks, RM_PERIOD_US * 1.e-6f, in, c->command};
        RMVelocity next = {0,0,0,0};
        motion(context, &cycle, &next);
        /* The web ABI accepts up to 5 m/s and 12 rad/s. A missing valid
           flag or non-finite component also fails these checks. */
        if (next.valid != 1 || !(next.forward*next.forward + next.left*next.left <= 25.f) ||
            !(next.ccw >= -12.f && next.ccw <= 12.f))
            return rm_offline_clear(c, RM_BAD_OUTPUT);
        c->command = next;
    }
    return c->status = RM_OK;
}

#ifdef __cplusplus
}
#endif
#endif
