#include <cassert>
#include <cstdio>
#include "config.h"
#include "drivers/bno085.h"
namespace bno085 {
#include "attitude_decode.inc"
}

struct Quaternion { float w, x, y, z; };

static Quaternion fromEuler(float roll, float pitch, float yaw) {
    const float cr=cosf(roll/2), sr=sinf(roll/2);
    const float cp=cosf(pitch/2), sp=sinf(pitch/2);
    const float cy=cosf(yaw/2), sy=sinf(yaw/2);
    return {cr*cp*cy+sr*sp*sy, sr*cp*cy-cr*sp*sy,
            cr*sp*cy+sr*cp*sy, cr*cp*sy-sr*sp*cy};
}

static void matrix(const Quaternion& q, float out[3][3]) {
    out[0][0]=1-2*(q.y*q.y+q.z*q.z);
    out[0][1]=2*(q.x*q.y-q.w*q.z);
    out[0][2]=2*(q.x*q.z+q.w*q.y);
    out[1][0]=2*(q.x*q.y+q.w*q.z);
    out[1][1]=1-2*(q.x*q.x+q.z*q.z);
    out[1][2]=2*(q.y*q.z-q.w*q.x);
    out[2][0]=2*(q.x*q.z-q.w*q.y);
    out[2][1]=2*(q.y*q.z+q.w*q.x);
    out[2][2]=1-2*(q.x*q.x+q.y*q.y);
}

int main() {
    bno085::Sample sample;
    constexpr float radians=0.01745329252f;
    // Independent matrix change of basis, M*R*M^T, across combined attitudes.
    constexpr int axis[3]={1,0,2};
    constexpr int sign[3]={1,1,-1};
    for (float roll : {-170.f,-120.f,-60.f,0.f,60.f,120.f,170.f}) {
        for (float pitch : {-170.f,-120.f,-60.f,0.f,60.f,120.f,170.f}) {
            for (float yaw : {-170.f,-90.f,0.f,90.f,170.f}) {
                const auto sensor=fromEuler(roll*radians,pitch*radians,yaw*radians);
                assert(bno085::decodeAttitude(sensor.w,sensor.x,sensor.y,sensor.z,sample));
                float raw[3][3], actual[3][3], angles[3][3];
                matrix(sensor,raw);
                matrix({sample.qw,sample.qx,sample.qy,sample.qz},actual);
                matrix(fromEuler(sample.roll,sample.pitch,sample.yaw),angles);
                for (int i=0;i<3;++i) {
                    for (int j=0;j<3;++j) {
                        const float expected=sign[i]*sign[j]*raw[axis[i]][axis[j]];
                        assert(fabsf(actual[i][j]-expected)<2e-5f);
                        assert(fabsf(angles[i][j]-expected)<2e-5f);
                    }
                }
            }
        }
    }
    const auto sensor=fromEuler(0,120*radians,0);
    assert(bno085::decodeAttitude(sensor.w,sensor.x,sensor.y,sensor.z,sample));
    assert(fabsf(sample.roll-120*radians)<1e-5f && fabsf(sample.pitch)<1e-5f);
    const auto last=sample;
    assert(!bno085::decodeAttitude(0,0,0,0,sample));
    assert(!bno085::decodeAttitude(NAN,0,0,0,sample));
    assert(!bno085::decodeAttitude(1,INFINITY,0,0,sample));
    assert(!bno085::decodeAttitude(1e30f,0,0,0,sample));
    assert(sample.roll==last.roll && sample.pitch==last.pitch && sample.qw==last.qw);
    assert(bno085::decodeAttitude(-2*sensor.w,-2*sensor.x,-2*sensor.y,-2*sensor.z,sample));
    assert(fabsf(sample.roll-last.roll)<1e-5f && fabsf(sample.pitch)<1e-5f);
    assert(fabsf(sample.qw*sample.qw+sample.qx*sample.qx+
                 sample.qy*sample.qy+sample.qz*sample.qz-1)<1e-5f);
    puts("attitude frame: matrix basis, combined/large angles, quaternion normalization and invalid samples PASS");
}
