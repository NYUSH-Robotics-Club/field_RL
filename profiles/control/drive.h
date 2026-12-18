#pragma once
// Standalone simulation ABI v1. No device, network, system or WASI imports.
#ifndef __cplusplus
#include <stdbool.h>
#endif
typedef struct Input {
    float dt, speed, yaw_rate;  // s, m/s, rad/s (body +Z)
    float forward, left, ccw;   // normalized operator commands
    bool boost, brake;
} Input;
typedef struct Motion { float forward, left, ccw; } Motion; // m/s, m/s, rad/s
static Motion output;
#ifdef __cplusplus
Motion update(const Input &in);
extern "C" {
#else
Motion update(const Input *in);
#endif
__attribute__((export_name("abi"))) int abi(void){return 1;}
__attribute__((export_name("step"))) void step(float dt,float v,float yaw,float f,float l,float r,int boost,int brake){
    const Input in = {dt,v,yaw,f,l,r,boost!=0,brake!=0};
#ifdef __cplusplus
    output = update(in);
#else
    output = update(&in);
#endif
}
__attribute__((export_name("forward"))) float forward(void){return output.forward;}
__attribute__((export_name("left"))) float left(void){return output.left;}
__attribute__((export_name("ccw"))) float ccw(void){return output.ccw;}
#ifdef __cplusplus
}
#endif
