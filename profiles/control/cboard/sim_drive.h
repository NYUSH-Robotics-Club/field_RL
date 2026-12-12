#ifndef RM_SIM_DRIVE_H
#define RM_SIM_DRIVE_H
/* Software-only, C11/C++17 driving adapter. No library, OS or device imports.
   Body axes: forward, left, up. Positive turn is counterclockwise. */
#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float forward, left, ccw;       /* Each axis in [-1,1]. */
    unsigned char boost, brake;     /* Either 0 or 1. */
} SimCommand;

typedef struct {
    float speed_mps;                /* Horizontal speed magnitude, not signed. */
    float yaw_radps;                /* Angular rate about body +Z. */
    float age_s;                    /* Supply 0 when no separate age exists. */
} SimFeedback;

typedef struct {
    unsigned long long elapsed_us; /* Accumulated virtual input time, not wall time. */
    unsigned long long step;
    float dt_s;
} SimClock;

typedef struct {
    float forward_mps, left_mps, ccw_radps;
} SimMotion;

/* Return 1 when all output fields have been written, otherwise 0. */
typedef int (*SimUpdate)(void *state, const SimClock *clock,
                         const SimCommand *command, const SimFeedback *feedback,
                         SimMotion *out);
typedef void (*SimReset)(void *state);

typedef struct {
    SimClock clock;
    void *state;
    SimUpdate update;
    SimReset reset;
    float max_mps, max_radps;
} SimDrive;

typedef enum {
    SIM_DRIVE_OK, SIM_DRIVE_IDLE, SIM_DRIVE_STALE, SIM_DRIVE_INVALID,
    SIM_DRIVE_REJECTED, SIM_DRIVE_BAD_OUTPUT
} SimStatus;

static inline int sim_in_range(float x, float low, float high) {
    return x >= low && x <= high; /* Also rejects NaN and both infinities. */
}

static inline SimStatus sim_stop(SimDrive *drive, SimMotion *out, SimStatus why) {
    if (out) out->forward_mps = out->left_mps = out->ccw_radps = 0.0f;
    if (drive && drive->reset) drive->reset(drive->state);
    return why;
}

static inline SimStatus sim_drive_step(SimDrive *drive, float dt_s,
                                       SimCommand cmd, SimFeedback fb,
                                       SimMotion *out) {
    if (!drive || !out || !drive->update ||
        !sim_in_range(drive->max_mps, 0.05f, 5.0f) ||
        !sim_in_range(drive->max_radps, 0.05f, 12.0f) ||
        !sim_in_range(dt_s, 0.000001f, 3600.0f) ||
        !sim_in_range(fb.age_s, 0.0f, 3600.0f) ||
        !sim_in_range(fb.speed_mps, 0.0f, 1000.0f) ||
        !sim_in_range(fb.yaw_radps, -1000.0f, 1000.0f) ||
        !sim_in_range(cmd.forward, -1.0f, 1.0f) ||
        !sim_in_range(cmd.left, -1.0f, 1.0f) ||
        !sim_in_range(cmd.ccw, -1.0f, 1.0f) || cmd.boost > 1 || cmd.brake > 1)
        return sim_stop(drive, out, SIM_DRIVE_INVALID);

    drive->clock.elapsed_us += (unsigned long long)((double)dt_s * 1000000.0 + 0.5);
    ++drive->clock.step;
    drive->clock.dt_s = dt_s;
    if (dt_s >= 0.25f || fb.age_s >= 0.25f)
        return sim_stop(drive, out, SIM_DRIVE_STALE);
    if (cmd.brake || !(cmd.forward || cmd.left || cmd.ccw))
        return sim_stop(drive, out, SIM_DRIVE_IDLE);

    float mag2 = cmd.forward * cmd.forward + cmd.left * cmd.left;
    if (mag2 > 1.0f) {
        float scale = 1.0f / __builtin_sqrtf(mag2);
        cmd.forward *= scale;
        cmd.left *= scale;
    }
    /* Catch callbacks that write only part of the result. */
    SimMotion next = {6.0f, 6.0f, 13.0f};
    if (drive->update(drive->state, &drive->clock, &cmd, &fb, &next) != 1)
        return sim_stop(drive, out, SIM_DRIVE_REJECTED);
    float limit = drive->max_mps;
    float norm2 = next.forward_mps * next.forward_mps + next.left_mps * next.left_mps;
    if (!(norm2 <= limit * limit * 1.000001f) ||
        !sim_in_range(next.ccw_radps, -drive->max_radps, drive->max_radps))
        return sim_stop(drive, out, SIM_DRIVE_BAD_OUTPUT);
    *out = next;
    return SIM_DRIVE_OK;
}

#ifdef __cplusplus
}
#endif
#endif
