// Generated with tools.build_drive --refresh-team. Reviewed movement expression only.
#include "drive.h"
enum Key { W=1, S=2, A=4, D=8, Q=64, E=128, Shift=16, Ctrl=32 };
struct Config { float max_translation, max_rotation; };
struct Output { Motion chassis; };
static float maximum(float a,float b){return a>b?a:b;}
Motion update(const Input &in) {
    if(in.brake) return {};
    const Config c{0.9f,1.2f};
    // Preserve continuous stick travel for non-keyboard input.
    auto analog=[](float v){return v!=0 && v!=1 && v!=-1;};
    if (analog(in.forward)||analog(in.left)||analog(in.ccw)) {
        float f=in.forward, l=in.left;
        float s=in.boost?1.f:.5f, k=c.max_translation*s/maximum(1.f,__builtin_sqrtf(f*f+l*l));
        return {f*k,l*k,in.ccw*c.max_rotation*s};
    }
    int active_keys=(in.forward>0?W:in.forward<0?S:0) | (in.left>0?A:in.left<0?D:0)
                    | (in.ccw>0?Q:in.ccw<0?E:0) | (in.boost?Shift:0);
    Output out{};
    float x = float(bool(active_keys & W)) - float(bool(active_keys & S));
    float y = float(bool(active_keys & A)) - float(bool(active_keys & D));
    const float norm = maximum(1.0f, __builtin_sqrtf(x * x + y * y));
    const float speed = (active_keys & Ctrl) ? 0.2f : (active_keys & Shift) ? 1.0f : 0.5f;
    out.chassis = {x / norm * c.max_translation * speed, y / norm * c.max_translation * speed,
                   (float(bool(active_keys & Q)) - float(bool(active_keys & E))) * c.max_rotation * speed};
    return out.chassis;
}
