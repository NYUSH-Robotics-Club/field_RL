#ifndef RM_SIM_CB_DEMO_H
#define RM_SIM_CB_DEMO_H
#include "sim_drive.h"

/* Example callback for profiles/import-example.json. */
#define DEMO_LINEAR_MPS 1.5f
#define DEMO_ANGULAR_RADPS 2.4f
typedef struct { float active_s; } DemoState;

static inline void demo_reset(void *state) {
    ((DemoState *)state)->active_s = 0.0f;
}

static inline int demo_update(void *state, const SimClock *clock,
                              const SimCommand *cmd, const SimFeedback *fb,
                              SimMotion *out) {
    DemoState *demo = (DemoState *)state;
    demo->active_s += clock->dt_s;
    if (demo->active_s > 0.20f) demo->active_s = 0.20f;
    float scale = (cmd->boost ? 1.0f : 0.5f) * (demo->active_s / 0.20f);
    /* A short ramp and a coasting example using simulated speed feedback. */
    float target = scale * DEMO_LINEAR_MPS;
    if (fb->speed_mps > target + 0.20f) target = 0.0f;
    out->forward_mps = cmd->forward * target;
    out->left_mps = cmd->left * target;
    out->ccw_radps = cmd->ccw * scale * DEMO_ANGULAR_RADPS;
    return 1;
}
#endif
