#include "drive.h"
// Precision mode: reduce small inputs and slew the commanded velocity.
static float approach(float before, float goal, float limit) {
    float d=goal-before;
    return before + (d>limit ? limit : d < -limit ? -limit : d);
}
Motion update(const Input &in) {
    if(in.brake) return {};
    float top=in.boost ? .7f : .3f;
    float x=in.forward, y=in.left;
    float n=__builtin_sqrtf(x*x+y*y);
    float scale=top*(n<1.f?n:1.f/n);
    return {approach(output.forward, x*scale, in.dt*1.5f),
            approach(output.left, y*scale, in.dt*1.5f),
            approach(output.ccw, in.ccw*(in.boost?.9f:.4f), in.dt*2.f)};
}
