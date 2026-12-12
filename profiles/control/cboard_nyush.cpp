#include "drive.h"
#include "cboard/nyush_omni.h"

// Link with the original standalone omni strategy as C, outside this project.
static SimDrive drive{{}, nullptr, sim_omni_update, nullptr,
                      SIM_OMNI_MAX_LINEAR, SIM_OMNI_MAX_ANGULAR};
Motion update(const Input &in) {
    SimMotion out{};
    sim_drive_step(&drive, in.dt,
        {in.forward, in.left, in.ccw, in.boost, in.brake},
        {in.speed, in.yaw_rate, 0.0f}, &out);
    return {out.forward_mps, out.left_mps, out.ccw_radps};
}
