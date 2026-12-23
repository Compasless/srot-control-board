// SCALED_IMU2 is what an accelerometer fixed to the hull would read, in the hull's axes.
// The hull's motion is chosen here; the chip's reports are made from it through the mounting,
// then go through the driver's own report code and the encoder.
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <initializer_list>
#include "config.h"
#include "control/body_frame.h"
#include "state_types.h"
using rotation::Quaternion;
using rotation::Vector;

struct Snap {
    bool sensors_valid = true, imu_ok = true, bno_imu_ok = true, acceleration_ok = true, depth_ok = false;
    float gx = 0, gy = 0, gz = 0, lx = 0, ly = 0, lz = 0, grx = 0, gry = 0, grz = 0;
    float mx = 0, my = 0, mz = 0, wtemp = 0;
    Vec3f bno_gyro{};
};
struct mavlink_message_t { int16_t v[9]; };
#define MAV_SYSTEM_ID 1
#define MAV_COMPONENT_ID 1
static mavlink_message_t sent;
static void mavlink_msg_scaled_imu2_pack(int, int, mavlink_message_t* m, uint32_t, int16_t a, int16_t b,
    int16_t c, int16_t d, int16_t e, int16_t f, int16_t g, int16_t h, int16_t i, int16_t) {
    *m = {{a, b, c, d, e, f, g, h, i}};
}
namespace mav { static bool tx(const mavlink_message_t& m) { sent = m; return true; } }
#include "scaled_imu.inc"

// The chip: X to starboard, Y forward, Z up.
static Vector toChip(Vector body) { return {body.y, body.x, -body.z}; }

int main() {
    constexpr float g = 9.80665f, rad = .01745329252f;
    for (float roll : {0.f, 25.f, -40.f})
        for (float pitch : {0.f, 15.f, -30.f})
            for (Vector motion : {Vector{0, 0, 0}, Vector{2, 0, 0}, Vector{0, 1.5f, 0}, Vector{0, 0, 3}}) {
                const auto hull = Quaternion::fromEuler(roll*rad, pitch*rad, 50*rad);
                const Vector rest = hull.inverse().rotate({0, 0, -g});      // held up against gravity
                const Vector earth = hull.inverse().rotate({18, 0, 31});
                Snap s;
                const Vector up = toChip(rest), chipField = toChip(earth), moved = toChip(motion);
                s.grx = up.x; s.gry = up.y; s.grz = up.z;
                s.mx = chipField.x; s.my = chipField.y; s.mz = chipField.z;
                struct { struct { Vector linearAcceleration; } un; } value{{moved}};
                struct { float lin_x, lin_y, lin_z; } out{};
#include "linear_report.inc"
                s.lx = out.lin_x; s.ly = out.lin_y; s.lz = out.lin_z;
                assert(sendScaledImu(s, 1));
                const Vector accel = (rest+motion)*(1000/g), field = earth*10;
                const float expected[] = {accel.x, accel.y, accel.z, 0, 0, 0, field.x, field.y, field.z};
                for (int i = 0; i < 9; ++i) assert(fabsf(sent.v[i]-expected[i]) <= 1.01f);
            }
    puts("imu wire frame: gravity, motion and field in the hull's axes over 36 cases");
}
