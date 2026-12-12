#include "drive.h"
#include "cboard/cb_demo.h"

// One state per WebAssembly worker. The browser ABI carries no feedback age.
static DemoState state{};
static SimDrive drive{{}, &state, demo_update, demo_reset,
                      DEMO_LINEAR_MPS, DEMO_ANGULAR_RADPS};

Motion update(const Input &in) {
    SimCommand command{in.forward, in.left, in.ccw, in.boost, in.brake};
    SimFeedback feedback{in.speed, in.yaw_rate, 0.0f};
    SimMotion next{};
    sim_drive_step(&drive, in.dt, command, feedback, &next);
    return {next.forward_mps, next.left_mps, next.ccw_radps};
}
