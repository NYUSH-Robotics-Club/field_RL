#ifndef RM_SIM_NYUSH_OMNI_H
#define RM_SIM_NYUSH_OMNI_H
#include "sim_drive.h"
#ifdef __cplusplus
extern "C" {
#endif
#include "chassis_strategy.h"
#ifdef __cplusplus
}
#endif

/* Virtual four-wheel fixture from arena/cart.py, matched to import-example.json.
   Indices are arbitrary simulation identifiers. No physical vehicle configuration. */
#define SIM_OMNI_MAX_LINEAR 1.5f
#define SIM_OMNI_MAX_ANGULAR 2.4f
#define SIM_OMNI_DX 0.195f
#define SIM_OMNI_DY 0.165f
#define SIM_OMNI_RADIUS 0.070f
#define SIM_OMNI_C 0.70710678118654752f
#define SIM_OMNI_RPM 9.54929658551372f

static inline int sim_omni_update(void *state, const SimClock *clock,
                                  const SimCommand *cmd, const SimFeedback *fb,
                                  SimMotion *out) {
    /* This upstream API is kinematic and does not consume a time/feedback loop. */
    (void)state;
    (void)clock;
    (void)fb;
    static const OmniChassisConfig fixture = {
        1, SIM_OMNI_MAX_LINEAR, SIM_OMNI_MAX_ANGULAR,
        {
            {1,  SIM_OMNI_DX,  SIM_OMNI_DY, SIM_OMNI_C, -SIM_OMNI_C, SIM_OMNI_RADIUS, 1.0f},
            {2,  SIM_OMNI_DX, -SIM_OMNI_DY, SIM_OMNI_C,  SIM_OMNI_C, SIM_OMNI_RADIUS, 1.0f},
            {3, -SIM_OMNI_DX,  SIM_OMNI_DY, SIM_OMNI_C,  SIM_OMNI_C, SIM_OMNI_RADIUS, 1.0f},
            {4, -SIM_OMNI_DX, -SIM_OMNI_DY, SIM_OMNI_C, -SIM_OMNI_C, SIM_OMNI_RADIUS, 1.0f}
        }
    };
    const ChassisStrategy *strategy = OmniChassisStrategy_Get();
    if (!strategy || !strategy->implemented || !strategy->compute ||
        strategy->execution != CHASSIS_EXECUTION_KINEMATICS) return 0;
    const float level = cmd->boost ? 1.0f : 0.5f;
    const ChassisKinematicsInput in = {
        cmd->forward * level, cmd->left * level, cmd->ccw * level,
        SIM_OMNI_MAX_LINEAR * SIM_OMNI_RPM / SIM_OMNI_RADIUS, &fixture
    };
    ChassisKinematicsOutput wheels;
    if (strategy->compute(&in, &wheels) != ROBOT_STATUS_OK ||
        wheels.drive_count != 4 || wheels.steer_count != 0) return 0;

    /* Return the *actual* upstream result (including common desaturation)
       to the existing browser body-velocity interface for this fixed geometry. */
    const float *v = wheels.drive_speed;
    const float k = SIM_OMNI_RADIUS / (4.0f * SIM_OMNI_C * SIM_OMNI_RPM);
    out->forward_mps = k * ( v[0] + v[1] + v[2] + v[3]);
    out->left_mps    = k * (-v[0] + v[1] + v[2] - v[3]);
    out->ccw_radps   = k * (-v[0] + v[1] - v[2] + v[3]) / (SIM_OMNI_DX + SIM_OMNI_DY);
    return 1;
}
#endif
