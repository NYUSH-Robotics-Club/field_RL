#pragma once
// Standalone simulation ABI v1. No device, network, system or WASI imports.
struct Input {
    float dt, speed, yaw_rate;  // s, m/s, rad/s (body +Z)
    float forward, left, ccw;   // normalized operator commands
    bool boost, brake;
};
struct Motion { float forward, left, ccw; }; // m/s, m/s, rad/s
Motion update(const Input &in);
static Motion output;
extern "C" {
__attribute__((export_name("abi"))) int abi(){return 1;}
__attribute__((export_name("step"))) void step(float dt,float v,float yaw,float f,float l,float r,int boost,int brake){
    output = update({dt,v,yaw,f,l,r,boost!=0,brake!=0});
}
__attribute__((export_name("forward"))) float forward(){return output.forward;}
__attribute__((export_name("left"))) float left(){return output.left;}
__attribute__((export_name("ccw"))) float ccw(){return output.ccw;}
}
