// RM Drive v1 demonstration. Offline virtual ticks only, with no bus imports.
#include "drive.h"
#include "ethercat/cycle.h"

static RMClock timeline{};
static uint32_t sample_id;

static float ramp(float current, float goal, float step) {
    const float diff = goal-current;
    return current + (diff > step ? step : diff < -step ? -step : diff);
}

// Example pure motion callback for profiles/import-example.json. Damp overspeed
// using the measured scalar speed and yaw rate. No device constants are read.
static void mobility(void *, const RMCycle *cycle, RMVelocity *out) {
    const RMSample &cmd = *cycle->sample;
    const RMVelocity &prev = cycle->previous;
    const float tier = cmd.boost ? 1.f : .5f;
    const float norm = __builtin_sqrtf(cmd.forward*cmd.forward + cmd.left*cmd.left);
    const float speed = 1.5f*tier*(norm > 1.f ? 1.f : norm);
    float goal = speed;
    if (cmd.speed > speed) goal -= .2f*(cmd.speed-speed);
    const float k = norm > 0 && goal > 0 ? goal/norm : 0.f;
    const float dx = cmd.forward*k - prev.forward, dy = cmd.left*k - prev.left;
    const float delta = __builtin_sqrtf(dx*dx + dy*dy), bound = 2.8f*cycle->dt;
    const float gain = delta > bound ? bound/delta : 1.f;
    float turn = cmd.ccw * tier * 2.4f;
    if (turn > 0 && cmd.yaw_rate > turn) {
        turn -= .2f*(cmd.yaw_rate-turn);
        if (turn < 0) turn = 0;
    } else if (turn < 0 && cmd.yaw_rate < turn) {
        turn += .2f*(turn-cmd.yaw_rate);
        if (turn > 0) turn = 0;
    }
    *out = {prev.forward + gain*dx, prev.left + gain*dy,
            ramp(prev.ccw,turn,5.5f*cycle->dt),1};
}

Motion update(const Input &in) {
    // The browser supplies one new sample per call; only external test hosts
    // using cycle.h can independently model dropped frames and sample age.
    const RMSample s = {++sample_id,0,in.forward,in.left,in.ccw,in.speed,in.yaw_rate,
                        unsigned(in.boost),unsigned(in.brake),1};
    const uint32_t elapsed = in.dt > 0 && in.dt <= .12f
                             ? uint32_t(in.dt*1000000.f + .5f) : 0;
    rm_offline_advance(&timeline,elapsed,&s,mobility,nullptr);
    const RMVelocity &v = timeline.command;
    if (!v.valid) return {};
    return {v.forward,v.left,v.ccw};
}

extern "C" {
__attribute__((export_name("ecsim_status"))) int ecsim_status(){return int(timeline.status);}
__attribute__((export_name("ecsim_ticks"))) unsigned ecsim_ticks(){return timeline.ticks;}
}
