// Synthetic unit arms and unit forces, no CAD, channel routing or flight class.
#include "control/allocator.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

int main() {
    using namespace allocator;
    static const frames::Thruster t[] = {
        {"x1",{0,1,0},{1,0,0}}, {"x2",{0,-1,0},{1,0,0}}, {"y",{0,0,0},{0,1,0}},
        {"z1",{1,0,0},{0,0,1}}, {"z2",{-1,0,0},{0,0,1}},
        {"z3",{0,1,0},{0,0,1}}, {"z4",{0,-1,0},{0,0,1}}};
    const frames::Frame frame={"unit_fixture",7,t};
    if (!beginNativeFixture(frame) || unactuatedMask()!=0 || thrusterCount()!=7) return 1;
    const float grid[]={-1.f,-.75f,-.5f,0.f,.5f,.75f,1.f};
    const float auth[]={2,1,4,2,2,2};
    int count=0;
    for (float h:grid) for (float p:grid) for (float r:grid) for (float x:grid) for (float y:grid) {
        const float d[AX_COUNT]={x,.4f,h,p,r,y};
        // The opposing horizontal pair can supply |x|+|yaw| <= 1.
        // At fixed pitch/roll differences the two vertical pairs have a
        // combined sum range of +/-(4-2|pitch|-2|roll|), in unit forces.
        const float scale=1.f/std::max({1.f,std::abs(x)+std::abs(y),
                                       std::abs(h)+.5f*(std::abs(p)+std::abs(r))});
        float u[ALLOC_MAX_THRUSTERS], w[AX_COUNT];
        const auto result=allocate(d,PRIO_UNIFORM,u);
        if (!result.ok || result.refused_mask || std::abs(scale-result.scale_translation)>2e-5f ||
            std::abs(scale-result.scale_attitude)>2e-5f || u[7]!=0.f) return 2;
        for (float v:u) if (!(std::abs(v)<=1.f)) return 3;
        achieved(u,w);
        for (int k=0;k<AX_COUNT;++k) if (!(std::abs(w[k]-scale*auth[k]*d[k])<2e-5f)) return 4;
        ++count;
    }
    if (begin(99)) return 5;
    float d[AX_COUNT]={1}, out[ALLOC_MAX_THRUSTERS];
    if (allocate(d,PRIO_UNIFORM,out).ok) return 6;
    for (float v:out) if (v!=0.f) return 7;
    std::printf("PASS: %d uniform requests vs analytic seven-station envelope\n",count);
}
