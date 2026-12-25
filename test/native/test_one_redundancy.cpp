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
    // Kept turning: the wrench stays, each upright thruster has its least, on one side of zero whatever is asked, and the way the
    // output moves is no more sudden than the demand's. At a limit the demand has them to itself.
    float was[ALLOC_MAX_THRUSTERS]={}; bool have=false;
    for (int k=0;k<4000;++k) {
        const float a=k*.002f;
        const float d[AX_COUNT]={.2f*std::sin(a),0,.05f*std::sin(3*a),.03f*std::sin(7*a),.04f*std::cos(5*a),.1f*std::cos(a)};
        float u[ALLOC_MAX_THRUSTERS],w0[AX_COUNT],w1[AX_COUNT];
        allocate(d,PRIO_UNIFORM,u); achieved(u,w0);
        float v[ALLOC_MAX_THRUSTERS]; std::copy(u,u+ALLOC_MAX_THRUSTERS,v);
        keepTurning(v,0.f,.25f);
        for (int j=0;j<7;++j) if (v[j]!=u[j]) return 8;
        keepTurning(v,.04f,.25f); achieved(v,w1);
        for (int i=0;i<AX_COUNT;++i) if (std::abs(w0[i]-w1[i])>1e-5f) return 9;
        for (int j=3;j<7;++j) {
            if (std::abs(v[j])<.0399f || (have && v[j]*was[j]<=0)) return 10;
            if (have && std::abs(v[j]-was[j])>.004f) return 11;
        }
        for (int j=0;j<3;++j) if (v[j]!=u[j]) return 12;
        std::copy(v,v+ALLOC_MAX_THRUSTERS,was); have=true;
    }
    if (!(was[5]<0 && was[6]<0 && was[3]>0 && was[4]>0)) return 13;      // z3 and z4 stand along the hull (+y): they push down
    { const float d[AX_COUNT]={0,0,1,0,0,0}; float u[ALLOC_MAX_THRUSTERS];
      allocate(d,PRIO_UNIFORM,u); keepTurning(u,.04f,.25f);
      for (float v:u) if (!(std::abs(v)<=1.f)) return 14; }
    if (begin(99)) return 5;
    float d[AX_COUNT]={1}, out[ALLOC_MAX_THRUSTERS];
    if (allocate(d,PRIO_UNIFORM,out).ok) return 6;
    for (float v:out) if (v!=0.f) return 7;
    std::printf("PASS: %d uniform requests vs analytic seven-station envelope\n",count);
}
