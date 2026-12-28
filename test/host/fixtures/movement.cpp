#include <vector>
#include <atomic>
#include <cassert>
#include <cstdio>
#include <cstring>
#include <string>
#include "state_types.h"
#include "comms/params.h"
#include "comms/mavlink_bridge.h"
#include "control/movement.h"
#ifdef SROT_FUSED_DISTANCE
#include "control/target_leg.h"
#include "comms/mission.h"
#endif
#include "control/attitude_control.h"
#include "move_token.h"
#include "control/frames.h"
namespace mixer {
int activeFrameClass() { return frames::CLASS_ARATI7; }
uint8_t activeOutputMask() { return 0x7f; }
}
SystemState g_state;
Params g_params{};
bool companionConfigured();
#include "companion_link.inc"
volatile uint32_t g_stack_hw[6]{};
#define MAV_CMD_SROT_MOVE 31000
static std::vector<mavlink_message_t> sent;
static bool accept_tx=true;
namespace mav {
bool tx(const mavlink_message_t& m) { sent.push_back(m); return true; }
bool txReliable(const mavlink_message_t& m,uint32_t) {
    if (!accept_tx) return false; sent.push_back(m); return true;
}
}
namespace mav_stream {
static void sendNamed(uint32_t,const char*,float) {}
static unsigned handoffs = 0;
static std::string said;
void queueStatusText(uint8_t,const char* text) { ++handoffs; said = text ? text : ""; }
void sendStatusText(uint8_t,const char*) {}
#include "move_reporting.inc"
}
static uint8_t s_cmd_src_sys=255, s_cmd_src_comp=190;
static bool kill_inhibit=false;
#ifdef SROT_DISTANCE_CONTROL
static uint64_t esp_timer_get_time() { return uint64_t(host_millis) * 1000; }
#ifdef SROT_FUSED_DISTANCE
static uint32_t pose_generation = 0;
#endif
#endif
#include "move_command_validation.inc"
static int command(float p[7]) {
    switch (MAV_CMD_SROT_MOVE) {
#include "move_command.inc"
    default: return 0;
    }
}
static void publish(uint32_t prev_mv_seq, FlightMode mode = FlightMode::AUTO,
                    bool depth_ok = true, bool armed = true) {
    struct { FlightMode mode; bool depth_ok; } in{mode, depth_ok};
    uint32_t preserve_auto_hold_seq = 0;
#include "move_publish.inc"
    if (preserve_auto_hold_seq) assert(preserve_auto_hold_seq == prev_mv_seq);
}
struct MoveInput {
    FlightMode mode=FlightMode::AUTO;
    bool depth_ok=true;
    uint32_t mv_seq=12, mv_retired_seq=0;
    uint8_t mv_type=(uint8_t)movement::Type::DIVE, mv_submode=0;
    float mv_primary=4, mv_speed=0, mv_aux=0, mv_timeout=2, yaw=0, depth=1;
#ifdef SROT_DISTANCE_CONTROL
    vision_speed_bench::Receiver companion_velocity;
#endif
};
static void startNew(const MoveInput& in,uint32_t& prev_mv_seq) {
#include "move_start.inc"
}
static movement::Demand tick(float depth, bool valid=true, float yaw=0, float yaw_rate=0,
                             bool new_depth=true) {
    host_millis+=20; bool running=false; int16_t rpm[8]{};
#ifdef SROT_FUSED_DISTANCE
    const uint64_t now = esp_timer_get_time();
    movement::setDistancePose({now,now,0,0,yaw,0,0,0,pose_generation});
    movement::setDistanceSample(g_state.control.companion_velocity,now);
#endif
    const uint32_t stamp = new_depth ? host_millis : host_millis - 200;
    return movement::update(0,0,yaw,0,0,yaw_rate,depth,rpm,.02f,running,true,valid,stamp);
}
static mavlink_command_ack_t ack(size_t i=0) {
    assert(i<sent.size() && sent[i].msgid==MAVLINK_MSG_ID_COMMAND_ACK);
    mavlink_command_ack_t a; mavlink_msg_command_ack_decode(&sent[i],&a); return a;
}
static void checkTurn(float degrees, bool absolute, float initial_degrees, float expected_degrees) {
    const float radians = (float)M_PI / 180.0f;
    const float initial = initial_degrees * radians;
    float yaw = initial, travelled = 0, rate = 0;
    bool halfway = false;
    movement::enter(1);
    movement::start(movement::Type::TURN, degrees, 90, absolute ? 1 : 0, 0, 20, initial, 1);
    for (int i = 0; i < 1000 && movement::outcome() == MoveOutcome::NONE; ++i) {
        const auto demand = tick(1, true, yaw, rate);
        if (fabsf(travelled) < 0.01f) {
            assert(isfinite(demand.yaw_rate_rad_s));
            assert(demand.yaw_rate_rad_s * expected_degrees > 0);
        }
        rate = isfinite(demand.yaw_rate_rad_s) ? demand.yaw_rate_rad_s : 0;
        travelled += rate * 0.02f;
        yaw = atan2f(sinf(initial + travelled), cosf(initial + travelled));
        if (fabsf(travelled - expected_degrees * radians * 0.5f) < 0.02f) {
            assert(fabsf(movement::progress() - 0.5f) < 0.03f);
            halfway = true;
        }
        if (demand.yaw_lock_valid) {
            const float target = initial + expected_degrees * radians;
            assert(fabsf(atan2f(sinf(demand.yaw_lock - target),
                              cosf(demand.yaw_lock - target))) < 1e-4f);
        }
    }
    assert(halfway && movement::outcome() == MoveOutcome::REACHED);
    assert(fabsf(travelled - expected_degrees * radians) < 0.031f);
}
// An arc on a hull that follows its yaw demand late, as in water: it ends on rate times seconds, and is no quicker than asked.
static void checkArc(float dps, float seconds, float initial_degrees) {
    const float radians = (float)M_PI / 180.0f, initial = initial_degrees * radians, asked = dps * seconds * radians;
    float travelled = 0, rate = 0, most = 0;
    movement::enter(1);
    movement::start(movement::Type::ARC, seconds, .3f, 0, dps, seconds + 10, initial, 1);
    for (int i = 0; i < 2000 && movement::outcome() == MoveOutcome::NONE; ++i) {
        const float yaw = atan2f(sinf(initial + travelled), cosf(initial + travelled));
        const auto demand = tick(1, true, yaw, rate);
        const float want = isfinite(demand.yaw_rate_rad_s) ? demand.yaw_rate_rad_s
                         : demand.yaw_lock_valid ? 2 * atan2f(sinf(demand.yaw_lock - yaw), cosf(demand.yaw_lock - yaw)) : 0;
        rate += (want - rate) * .02f / .4f;
        travelled += rate * .02f;
        most = fmaxf(most, fabsf(rate));
    }
    printf("arc: %.0f deg/s for %.0f s from %.0f: turned %.1f of %.0f, at most %.1f deg/s\n", dps, seconds, initial_degrees, travelled / radians,
           dps * seconds, most / radians);
    assert(movement::outcome() == MoveOutcome::REACHED);
    assert(fabsf(travelled - asked) < 3 * radians);
    assert(most < fabsf(dps) * 1.5f * radians);
}
#ifdef SROT_FUSED_DISTANCE
// MOVE_HOLD_XY on a hull in a current: how far the hull is from where a turn or a dive
// began, at its worst and at its end. The body is test_pos_hold.cpp's: linear drag, full
// demand 1 m/s^2, the camera 25 Hz and 60 ms late. `arm` is a camera offset nobody
// removed, metres ahead of the point the hull turns about.
struct Stay { float worst, end, seconds; };
struct Sea {
    float current; bool camera; float arm;
    float n = 0, e = 0, vn = 0, ve = current, yaw = 0, rate = 0, depth = .4f, lock = NAN, aside = 0, ahead = 0;
    struct { uint32_t t; float vx, vy; } late[4]{};
    Sea(float c, bool cam, float a) : current(c), camera(cam), arm(a) {
        ++pose_generation;
        movement::enter(depth);
    }
    void step(bool move) {
        static uint32_t sample = 0;
        auto& flow = g_state.control.companion_velocity;
        const float c = cosf(yaw), s_ = sinf(yaw);
        ++sample;
        late[sample % 4] = {host_millis, c*vn + s_*ve, -s_*vn + c*ve + rate*arm};
        const auto& seen = late[(sample + 1) % 4];           // three ticks, 60 ms ago
        if (camera && seen.t && sample % 2 == 0) {
            const uint64_t now = esp_timer_get_time();
            flow.observe(true, now, uint64_t(seen.t)*1000, seen.vx, seen.vy, 4e-4f, 4e-4f);
        }
        const auto d = tick(depth, true, yaw, rate);
        aside = d.lat; ahead = d.fwd;
        if (!move) return;
        if (d.yaw_lock_valid) lock = d.yaw_lock;
        const bool turning = isfinite(d.yaw_rate_rad_s);
        if (turning) lock = NAN;
        const float want = turning ? d.yaw_rate_rad_s
            : isfinite(lock) ? 2 * atan2f(sinf(lock - yaw), cosf(lock - yaw)) : 0;
        rate += (want - rate) * .2f;
        yaw = atan2f(sinf(yaw + rate*.02f), cosf(yaw + rate*.02f));
        depth = d.depth_target;
        // The current is water moving at `current` east: drag pulls the hull to its speed.
        vn += (c*d.fwd - s_*d.lat - .5f*vn) * .02f;
        ve += (s_*d.fwd + c*d.lat - .5f*(ve - current)) * .02f;
        n += vn*.02f; e += ve*.02f;
    }
};
// The whole way of a sighting: queue, place, SROT_MOVE type 11, the outcome and its reason. A thing 3 m
// ahead and 0.8 to the right, seen 12 times a second and 120 ms late, in a current.
static void checkFlightToASeenThing() {
    using movement::Type;
    const auto fly = [](uint8_t axes, int number, bool seen, float& aside, float& left, float& took) {
        g_state.control.companion_velocity = {};
        Sea sea(.03f, true, 0);
        const float tn = 3, te = .8f;
        struct { uint64_t us = 0; float bearing = 0, range = 0; } late[6];
        const auto look = [&](int i) {
            movement::trackTargets(esp_timer_get_time());
            const auto old = late[i % 6];
            late[i % 6] = {esp_timer_get_time(), std::remainder(std::atan2(te - sea.e, tn - sea.n) - sea.yaw, 6.2831853f),
                           std::hypot(te - sea.e, tn - sea.n)};
            if (!seen || !old.us || i % 4) return;
            target_track::Sighting s;
            s.capture_us = old.us; s.bearing = old.bearing; s.range = old.range; s.name = 7;
            assert(movement::offerSighting(s));
        };
        for (int i = 0; i < 100; ++i) { sea.step(false); look(i); }
        movement::start(Type::TARGET, 1.0f, .3f, axes, float(number), 30, sea.yaw, .4f, sea.yaw);
        int i = 0;
        for (; i < 2000 && movement::outcome() == MoveOutcome::NONE; ++i) { sea.step(true); look(i); }
        aside = std::remainder(std::atan2(te - sea.e, tn - sea.n) - sea.yaw, 6.2831853f) * std::hypot(te - sea.e, tn - sea.n);
        left = std::hypot(te - sea.e, tn - sea.n);
        took = i * .02f;
        return movement::outcome();
    };
    float aside, left, took;
    assert(fly(target_leg::ASIDE | target_leg::AHEAD, 7, true, aside, left, took) == MoveOutcome::REACHED);
    printf("a seen thing, aside and ahead: %.1f s, %.3f m aside, %.2f m left of 1.00\n", took, aside, left);
    assert(std::fabs(aside) < .06f && std::fabs(left - 1) < .12f);
    movement::TargetRecord record;
    assert(movement::targetRecord(record) && record.data[3] == 7 && record.data[1] > 50 &&
           std::fabs(record.data[4] - 1) < .15f && std::fabs(record.data[5]) < .1f);
    assert(fly(target_leg::TURN, 7, true, aside, left, took) == MoveOutcome::REACHED && std::fabs(aside) < .12f);
    // Another number than what is seen: nothing to fly to, and it says so.
    assert(fly(target_leg::ASIDE, 8, true, aside, left, took) == MoveOutcome::TARGET_LOST);
    assert(mav_stream::said == "TARGET lost: not seen" && took > 2.9f && took < 3.3f);
}
// `from`: the first tick of the move at which the camera gives a speed, for a hull whose floor comes into sight on the way down.
static Stay stay(movement::Type type, float primary, float current, bool camera, float arm, int from = 0) {
    Sea sea(current, camera && !from, arm);
    if (from) g_state.control.companion_velocity = {};
    Stay out{0, 0, 0};
    for (int i = 0; i < 20; ++i) sea.step(false);            // poses and samples to start from
    movement::start(type, primary, 0, 0, 0, 20, 0, .4f);
    for (int i = 0; i < 1000 && movement::outcome() == MoveOutcome::NONE; ++i) {
        if (camera && i >= from) sea.camera = true;
        sea.step(true);
        out.seconds += .02f;
        out.end = hypotf(sea.n, sea.e);
        out.worst = fmaxf(out.worst, out.end);
    }
    assert(movement::outcome() == MoveOutcome::REACHED);
    return out;
}
// Where a leg ends, from where it began, after `learn` seconds of holding a point.
struct End { float n, e, yaw; };
static End leg(movement::Type type, float primary, float speed, float aux, float current, float learn) {
    Sea sea(current, true, 0);
    for (int i = 0; i < 20; ++i) sea.step(false);
    if (learn > 0) {
        movement::start(movement::Type::HOLD, learn, 0, 0, 0, learn + 5, sea.yaw, .4f);
        for (int i = 0; i < 5000 && movement::outcome() == MoveOutcome::NONE; ++i) sea.step(true);
    }
    const float n = sea.n, e = sea.e, yaw = sea.yaw;
    movement::start(type, primary, speed, 0, aux, 60, yaw, .4f);
    for (int i = 0; i < 4000 && movement::outcome() == MoveOutcome::NONE; ++i) sea.step(true);
    assert(movement::outcome() == MoveOutcome::REACHED);
    return {sea.n - n, sea.e - e, sea.yaw - yaw};
}
static void checkLegsInACurrent() {
    using movement::Type;
    const float hold_ms = 60.1f;                             // past Hold::CARRY_US: nothing carried
    const auto forget = [&] { host_millis += uint32_t(hold_ms * 1000); };
    // A curve through movement.cpp: 2 m through 90 degrees ends at (2/pi*2, 2/pi*2), 5 cm/s across.
    for (float turn : {90.0f, -90.0f}) {
        forget();
        const End c = leg(Type::DIST, 2, .2f, turn, .05f, 0);
        const float r = 4 / (float)M_PI, side = turn > 0 ? r : -r;
        const float miss = hypotf(c.n - r, c.e - side), off = fabsf(c.yaw - turn * (float)M_PI / 180);
        printf("2 m curve through %.0f deg in 5 cm/s: miss %.3f m, heading off %.2f deg\n",
               turn, miss, off * 57.3f);
        assert(miss < .05f && off < .05f);
    }
    // A timed leg goes ahead by the clock and keeps its line by the camera: begun while the hull still slides aside, in a current from the side, and with
    // the camera gone in the middle. Without a camera it pushes nowhere it was not asked to.
    for (Type type : {Type::FWD, Type::BACK, Type::RIGHT}) for (float current : {0.f, .05f}) for (int sees : {2, 1, 0}) {
        forget();
        g_state.control.companion_velocity = {};
        Sea sea(current, sees > 0, 0);
        for (int i = 0; i < 20; ++i) sea.step(false);
        const bool sway = type == Type::RIGHT;
        if (sway) { sea.yaw = (float)M_PI / 2; for (int i = 0; i < 20; ++i) sea.step(false); }      // so the current is across again
        sea.ve = current + (sees ? .1f : 0.f);
        const float e0 = sea.e;
        movement::start(type, 7, .2f, 0, 0, 60, sea.yaw, .4f);
        float most = 0;
        for (int i = 0; i < 1000 && movement::outcome() == MoveOutcome::NONE; ++i) {
            if (sees == 1) sea.camera = i < 100 || i > 160;                                          // 1.2 s of it gone
            sea.step(true);
            most = fmaxf(most, fabsf(sway ? sea.ahead : sea.aside));
        }
        const float off = sea.e - e0;                        // aside, it heads east and goes south: the line lies north to south in all three
        printf("%s 7 s, current %.2f, camera %s: %.3f m off its line, pushes across with %.2f at most\n", type == Type::FWD ? "ahead" : type == Type::BACK ? "astern" : "aside",
               current, sees == 2 ? "on" : sees ? "gone for 1.2 s" : "off", off, most);
        assert(movement::outcome() == MoveOutcome::REACHED);
        assert(sees == 2 ? fabsf(off) < .01f : sees ? fabsf(off) < .10f : most < .001f);
    }
    forget();
}
// A line that dives 0.6 m and climbs it again over 1.2 m of way each. The hull here is always as deep as it is told, so what is measured is how late
// the board tells it: 0.15 m/s of climb was asked of a depth target that goes at MOVE_DEPTH_RATE, 0.10, and a hull was 38 cm late (2026-12-28).
static void checkALineThatClimbs() {
    const int n = 5;
    const float x[n] = {1.5f, 3.0f, 4.2f, 5.4f, 7.0f}, z[n] = {.6f, .6f, 1.2f, .6f, .7f};
    const float rate = g_params.move_depth_rate, cruise = g_params.move_cruise_max;
    g_params.move_depth_rate = DEF_MOVE_DEPTH_RATE;
    mavlink_message_t m;
    mavlink_msg_mission_count_pack(255, 191, &m, MAV_SYSTEM_ID, MAV_COMPONENT_ID, n, MAV_MISSION_TYPE_MISSION, 0);
    assert(mission::handle(m));
    int64_t sum = 0;
    path_leg::Line line;
    for (int i = 0; i < n; ++i) {
        mavlink_msg_mission_item_int_pack(255, 191, &m, MAV_SYSTEM_ID, MAV_COMPONENT_ID, i, MAV_FRAME_LOCAL_FRD, MAV_CMD_NAV_WAYPOINT, 0, 1, 0, 0, 0,
                                          NAN, int32_t(lroundf(1e4f * x[i])), 0, z[i], MAV_MISSION_TYPE_MISSION);
        assert(mission::handle(m));
        sum += (i + 1) * (int64_t(lroundf(1e4f * x[i])) + 5 * lroundf(1000 * z[i]) + 7 * int64_t(999999));
    }
    path_leg::Points& p = line.points();
    p.n = n;
    for (int i = 0; i < n; ++i) { p.ahead[i] = x[i]; p.right[i] = 0; p.depth[i] = z[i]; p.heading[i] = NAN; p.speed[i] = 0; }
    assert(line.make(.4f, .3f, path_leg::Heading::ALONG, path_leg::Limits{}));
    host_millis += 60100;
    Sea sea(0, true, 0);
    for (int i = 0; i < 20; ++i) sea.step(false);
    const float n0 = sea.n;
    movement::start(movement::Type::PATH, n, .3f, uint8_t(path_leg::Heading::ALONG), float(sum % 65521), 120, sea.yaw, .4f);
    float worst = 0, took = 0;
    for (int i = 0; i < 6000 && movement::outcome() == MoveOutcome::NONE; ++i) {
        sea.step(true);
        took += .02f;
        float near = 1e9f, deep = 0;
        for (float s = 0; s <= line.length(); s += .01f) {
            const auto at = line.at(s);
            if (fabsf(at.ahead - (sea.n - n0)) < near) { near = fabsf(at.ahead - (sea.n - n0)); deep = at.depth; }
        }
        if (sea.n - n0 > 1.5f) worst = fmaxf(worst, fabsf(sea.depth - deep));
    }
    printf("a line that dives and climbs: %.0f s, told its depth %.0f cm late at worst\n", took, 100 * worst);
    assert(movement::outcome() == MoveOutcome::REACHED);
    assert(worst < .12f);
    g_params.move_depth_rate = rate; g_params.move_cruise_max = cruise;
}
// Ten legs, each begun as a wave has the hull swung 5 degrees to starboard: they lie on one line,
// and four relative quarter turns come back to the heading they began on. Without the held heading
// each locks the swing: 10 legs walked 14 degrees off (simulated board, 2026-12-24).
static void checkMovesKeepTheHeldHeading() {
    using movement::Type;
    constexpr float swing = 5 * (float)M_PI / 180;
    const auto run = [&](Type type, float primary, float aux, int times, bool told) {
        host_millis += 60100;
        Sea sea(0, true, 0);
        float held = 0;
        for (int k = 0; k < times; ++k) {
            sea.yaw = held + swing;
            for (int i = 0; i < 20; ++i) sea.step(false);
            movement::start(type, primary, .2f, 0, aux, 60, sea.yaw, .4f, told ? held : NAN);
            for (int i = 0; i < 4000 && movement::outcome() == MoveOutcome::NONE; ++i) sea.step(true);
            assert(movement::outcome() == MoveOutcome::REACHED);
            assert(isfinite(sea.lock));
            held = sea.lock;
        }
        return End{sea.n, sea.e, held};
    };
    const End straight = run(Type::DIST, .5f, 0, 10, true), walked = run(Type::DIST, .5f, 0, 10, false);
    printf("ten 0.5 m legs on a swinging hull: %.3f m aside, heading %.2f deg; each on its own heading %.3f m, %.1f deg\n",
           straight.e, straight.yaw * 57.3f, walked.e, walked.yaw * 57.3f);
    assert(fabsf(straight.e) < .05f && fabsf(straight.yaw) < 1e-4f && fabsf(straight.n - 5) < .1f);
    assert(walked.e > 1 && walked.yaw > 9 * swing);          // the defect, or this proves nothing
    const End round = run(Type::TURN, 90, 0, 4, true);
    assert(fabsf(atan2f(sinf(round.yaw), cosf(round.yaw))) < 1e-3f);
    // Half a radian off is not a hull holding that heading: the leg takes its own.
    movement::start(Type::HOLD, 1, 0, 0, 0, 5, .5f, .4f, 0);
    const auto d = tick(.4f, true, .5f);
    assert(d.yaw_lock_valid && fabsf(d.yaw_lock - .5f) < 1e-6f);
    movement::cancel(.4f, true);
    host_millis += 60100;
}
static void checkMovesHoldTheirPoint() {
    using movement::Type;
    const float rate = g_params.move_depth_rate, yaw_rate = g_params.move_yaw_rate;
    g_params.move_depth_rate = .1f; g_params.move_yaw_rate = 45;
    // Bars, set before the first run: a 90 degree turn and a 0.4 m dive in a 5 cm/s
    // current end within 5 cm of where they began and under half of what the current
    // takes; still water costs under 1 cm; no longer to finish; without flow, or with
    // the switch off, exactly the old move. A 5 cm camera offset nobody removed was to
    // cost a turn under its own chord, 7.1 cm, and cost 8.7: so 1 holds dives alone, and
    // the bar here is that it stays bounded, under twice the offset.
    for (const auto& [type, primary] : {std::pair<Type, float>{Type::TURN, 90}, {Type::DIVE, .8f}}) {
        const char* name = type == Type::TURN ? "turn" : "dive";
        g_params.move_hold_xy = 0;
        const Stay off = stay(type, primary, .05f, true, 0);
        g_params.move_hold_xy = type == Type::TURN ? 2 : 1;
        const Stay on = stay(type, primary, .05f, true, 0);
        const Stay blind = stay(type, primary, .05f, false, 0);
        const Stay still = stay(type, primary, 0, true, 0);
        const Stay arm = stay(type, primary, 0, true, .05f);
        printf("%s in 5 cm/s: free %.3f m, held %.3f (worst %.3f), no flow %.3f; still %.3f, 5 cm arm %.3f; %.1f s against %.1f s\n",
               name, off.end, on.end, on.worst, blind.end, still.worst, arm.worst, on.seconds, off.seconds);
        assert(on.worst < .05f && on.end < .5f * off.end);
        // A hull rocking at the surface has no camera speed to start from. It comes a second into the first dive, and the hold with it:
        // a whole dive without one slid 0.7 m astern into the wall of the starting zone (simulated, 2026-12-27).
        const Stay later = stay(type, primary, .05f, true, 0, 50);
        printf("%s, the floor in sight after 1 s: %.3f m\n", name, later.end);
        assert(later.end < .5f * off.end);
        assert(fabsf(blind.end - off.end) < 1e-4f);
        assert(still.worst < .01f);
        assert(arm.worst < .1f);
        assert(fabsf(on.seconds - off.seconds) < .1f);
        hold_record::Snapshot snap;
        assert(movement::holdSnapshot(snap) && snap.kind == 3 && snap.holding);
    }
    g_params.move_hold_xy = DEF_MOVE_HOLD_XY;                // a turn as shipped stays; with 1 it does not
    assert(stay(Type::TURN, 90, .05f, true, 0).end < .05f);
    g_params.move_hold_xy = 1;
    assert(stay(Type::TURN, 90, .05f, true, 0).end > .1f);
    g_params.move_hold_xy = 0; g_params.move_depth_rate = rate; g_params.move_yaw_rate = yaw_rate;
}
#endif
int main() {
    g_state.initMutexes(); host_millis=100;
    g_state.control.armed = true;
    g_state.control.mode = FlightMode::DEPTH_HOLD;
    const float invalid[][7] = {
        {0, -1, .3f, 0, 5, 0, 0}, {0, 601, .3f, 0, 5, 0, 0},
        {0, 1, -.1f, 0, 5, 0, 0}, {0, 1, 1.1f, 0, 5, 0, 0},
        {0, 1, .3f, 0, -1, 0, 0}, {0, 1, .3f, 0, 1e20f, 0, 0},
        {4, 361, 0, 0, 5, 0, 0}, {4, 90, -1, 0, 5, 0, 0},
        {4, 90, .5f, 0, 5, 0, 0}, {4, 90, 361, 0, 5, 0, 0},
        {5, -1, 0, 0, 5, 0, 0}, {5, 11, 0, 0, 5, 0, 0},
        {7, -1, 0, 0, 5, 0, 0}, {7, 1e20f, 0, 0, 5, 0, 0},
        {8, 0, 0, 0, 5, 0, 0}, {8, 1.5f, 0, 0, 5, 0, 0},
        {8, 151, 0, 0, 5, 0, 0}, {8, 1e20f, 0, 0, 5, 0, 0},
        {9, 1, .3f, 361, 5, 0, 0}, {9, 1, .3f, -361, 5, 0, 0}
    };
    for (const auto& request : invalid) {
        float params[7];
        for (int i=0; i<7; ++i) params[i] = request[i];
        assert(command(params) == MAV_RESULT_DENIED);
        assert(g_state.control.mode == FlightMode::DEPTH_HOLD);
        assert(g_state.control.mv_seq == 0 && sent.empty());
    }
    MoveInput retired;
    retired.mv_retired_seq = retired.mv_seq;
    uint32_t consumed = 0;
    startNew(retired, consumed);
    assert(consumed == 0 && movement::type() == movement::Type::NONE);
    g_state.control.armed=true;
    float p[7]={5,3,0,0,1,0,0};
    assert(command(p)==MAV_RESULT_IN_PROGRESS);
    assert(g_state.mtx_control->misses==0 && sent.size()==1);
    mavlink_heartbeat_t hb; mavlink_msg_heartbeat_decode(&sent[0],&hb);
    assert(hb.base_mode&MAV_MODE_FLAG_SAFETY_ARMED);
    assert(hb.custom_mode==(uint32_t)FlightMode::AUTO);
    sent.clear();
    g_state.mtx_control->fail_next=1;
    mav_stream::sendHeartbeatNow(); assert(sent.empty()); // no invented disarmed heartbeat

    g_params.move_depth_rate=.2f; g_params.move_brake_k=.2f;
    g_params.move_brake_gain=.3f; g_params.move_cruise_max=.5f;
    g_params.move_accel=.3f; g_params.pilot_yaw_rate=90;
    movement::enter(1); movement::start(movement::Type::DIVE,4,0,0,0,.1f,0,1);
    for (int i=0;i<20;++i) {
        auto d=tick(1.05f);
        if (i>=5) assert(fabsf(d.depth_target-1.05f)<1e-6f);
    }
    assert(movement::type()==movement::Type::NONE);
    assert(movement::outcome()==MoveOutcome::TIMED_OUT);
    movement::enter(1); movement::start(movement::Type::DIVE,4,0,0,0,.1f,0,1);
    for (int i=0;i<20;++i) assert(isfinite(tick(NAN,false).depth_target));
    assert(movement::outcome()==MoveOutcome::TIMED_OUT);
    // A hull holding at its goal with the Bar30's +-2 cm noise: the windowed rate never
    // settles (the 2026-12-18 timeouts); the fused rate does. Outside 5 cm it does not.
    const auto noisyDive = [&](float rate, float at) {
        movement::setFusedDepthRate(rate);
        movement::enter(1); movement::start(movement::Type::DIVE,1.02f,0,0,0,10,0,1);
        for (int i=0;i<100 && movement::outcome()==MoveOutcome::NONE;++i)
            tick(at + ((i & 1) ? 0.02f : -0.02f));
        const MoveOutcome o = movement::outcome();
        movement::cancel(at, true);
        movement::setFusedDepthRate(NAN);
        return o;
    };
    assert(noisyDive(NAN, 1.02f) == MoveOutcome::NONE);     // the defect, kept as a fallback
    assert(noisyDive(0.2f, 1.02f) == MoveOutcome::NONE);    // still moving
    assert(noisyDive(0.01f, 1.10f) == MoveOutcome::NONE);   // 8 cm off: outside the band
    assert(noisyDive(0.01f, 1.02f) == MoveOutcome::REACHED);
    {   // Late Bar30 samples (older than 100 ms) do not stop a fused-rate arrival.
        movement::setFusedDepthRate(0.01f);
        movement::enter(1); movement::start(movement::Type::DIVE,1.02f,0,0,0,10,0,1);
        for (int i=0;i<100 && movement::outcome()==MoveOutcome::NONE;++i) tick(1.02f, true, 0, 0, (i % 3) == 0);
        assert(movement::outcome()==MoveOutcome::REACHED);
        movement::cancel(1.02f, true); movement::setFusedDepthRate(NAN);
    }
    // A leg reverses from the speed it reached, not the one it was asked for. At
    // MOVE_ACCEL 0.3 a 0.5 s leg asked for 0.5 only ever gets to 0.15.
    const auto brakeOf = [&](float seconds, bool cut) {
        movement::enter(1); movement::start(movement::Type::FWD,seconds,.5f,0,0,30,0,1);
        float top = 0, back = 0; int ticks = 0;
        for (int i = 0; i < 500 && movement::outcome() == MoveOutcome::NONE; ++i) {
            if (cut && i == 20) { movement::abort(1, true); cut = false; }
            const auto d = tick(1);
            top = max(top, d.fwd);
            if (d.fwd < 0) { back = min(back, d.fwd); ++ticks; }
        }
        for (int i = 0; i < 20; ++i) { const auto d = tick(1); if (d.fwd < 0) { back = min(back, d.fwd); ++ticks; } }
        assert(top > 0 && fabsf(back + g_params.move_brake_gain * top) < 1e-4f);
        assert(ticks * 20.0f <= g_params.move_brake_k * top * 1000.0f + 40.0f);
        movement::cancel(1, true);
        return top;
    };
    assert(fabsf(brakeOf(.5f, false) - .15f) < .02f);
    assert(fabsf(brakeOf(4, false) - .5f) < 1e-4f);   // a full leg brakes as it always did
    assert(brakeOf(4, true) < .2f);                   // so does one cut short
    movement::enter(1); movement::start(movement::Type::DIVE,1.02f,0,0,0,2,0,1);
    tick(1.02f);
    assert(movement::outcome()==MoveOutcome::NONE);
    for (int i=0;i<15;++i) tick(0.91f + i * 0.015f);
    assert(movement::outcome()==MoveOutcome::NONE);
    for (int i=0;i<30;++i) tick(1.02f, true, 0, 0, false);
    assert(movement::outcome()==MoveOutcome::NONE);
    for (int i=0;i<28;++i) tick(1.02f);
    assert(movement::outcome()==MoveOutcome::REACHED);
    assert(movement::type()==movement::Type::NONE);
    // Completion survives a missed publication even if active was never published.
    g_state.mtx_control->fail_next=1; publish(11); assert(g_state.control.mv_done_seq==0);
    publish(11); assert(g_state.control.mv_done_seq==11);
    assert(g_state.control.mv_done_outcome==MoveOutcome::REACHED);
    assert(g_state.control.mode==FlightMode::AUTO); // awaiting a different sequence

    g_state.control.mv_seq=11;
    g_state.control.mv_done_seq=0;
    g_state.control.sp_stamp_ms=100;
    g_state.control.pilot_source_valid=true;
    publish(11);
    assert(g_state.control.mode==FlightMode::DEPTH_HOLD && mav_stream::handoffs==1);
    assert(g_state.control.sp_stamp_ms==0 && g_state.control.pilot_resume_pending);
    assert(!g_state.control.pilot_source_valid);
    assert(g_state.control.pilot_resume_after_ms==host_millis);
    g_state.control.mode=FlightMode::AUTO;
    publish(11);
    assert(g_state.control.mode==FlightMode::AUTO && mav_stream::handoffs==1); // explicit re-entry

    g_state.control.mv_done_seq=0;
    g_state.control.mode=FlightMode::SURFACE;
    publish(11);
    assert(g_state.control.mode==FlightMode::SURFACE && mav_stream::handoffs==1);
    g_state.control.mv_done_seq=0;
    g_state.control.mode=FlightMode::AUTO;
    publish(11, FlightMode::AUTO, false, false);
    assert(g_state.control.mode==FlightMode::AUTO && mav_stream::handoffs==1); // disarm wins
    g_state.control.mv_done_seq=0;
    publish(11, FlightMode::AUTO, false);
    assert(g_state.control.mode==FlightMode::STABILIZE && mav_stream::handoffs==2);
    // AUTO re-entry and a new request cannot erase an unpublished old result.
    movement::enter(1);
    assert(movement::outcome()==MoveOutcome::REACHED);
    g_state.control.mv_done_seq=0;
    uint32_t previous=11; MoveInput next;
    g_state.mtx_control->fail_next=1; startNew(next,previous);
    assert(previous==11 && movement::type()==movement::Type::NONE);
    startNew(next,previous);
    assert(previous==12 && movement::type()==movement::Type::DIVE);
    assert(g_state.control.mv_done_seq==11 && g_state.control.mv_done_outcome==MoveOutcome::REACHED);
    movement::enter(1); movement::start(movement::Type::TURN,90,30,0,0,.1f,0,1);
    for (int i=0;i<20;++i) tick(1);
    assert(movement::outcome()==MoveOutcome::TIMED_OUT);
    movement::enter(1); movement::start(movement::Type::TURN,90,30,0,0,2,0,1);
    for (int i=0;i<18;++i) {
        const auto demand = tick(1, true, 1.57f, 1.0f);
        assert(demand.yaw_lock_valid && movement::outcome()==MoveOutcome::NONE);
    }
    for (int i=0;i<15;++i) {
        tick(1, true, 1.57f);
        assert(movement::outcome()==MoveOutcome::NONE);
    }
    tick(1, true, 1.57f);
    assert(movement::outcome()==MoveOutcome::REACHED);
    checkTurn(270, false, 0, 270);
    checkTurn(360, false, 0, 360);
    checkTurn(-360, false, 0, -360);
    checkTurn(270, false, 170, 270);
    checkTurn(270, true, 0, -90);
    for (float dps : {9.0f, 20.0f, 30.0f, -20.0f}) checkArc(dps, 5, 170);
    checkArc(40, 10, 0);                                    // more than once round
    movement::enter(1);
    movement::start(movement::Type::STYLE, 1, 0, 0, 0, 30, 0, 1);
    int16_t style_rpm[8]{};
    bool style_running = false;
    for (int i = 0; i < 100; ++i) {
        host_millis += 20;
        movement::update(0, 0, 0, i % 2 ? -1.5707963f : 1.5707963f,
            0, 0, 1, style_rpm, .02f, style_running, true, true, host_millis);
        assert(style_running && movement::outcome() == MoveOutcome::NONE);
    }
    assert(movement::progress() < .001f);
    for (int i = 0; i < 220 && movement::outcome() == MoveOutcome::NONE; ++i) {
        host_millis += 20;
        movement::update(0, 0, 0, 1.5707963f, 0, 0, 1,
            style_rpm, .02f, style_running, true, true, host_millis);
    }
    assert(movement::outcome() == MoveOutcome::REACHED);
    movement::enter(1);
    movement::start(movement::Type::STYLE, 1, 0, 0, 0, 30, 0, 1);
    for (int i = 0; i < 700 && movement::outcome() == MoveOutcome::NONE; ++i) {
        host_millis += 20;
        movement::update(0, 0, 0, 0, 0, 0, 1, style_rpm,
                         .02f, style_running, true, true, host_millis);
    }
    assert(movement::outcome() == MoveOutcome::TIMED_OUT);
    movement::enter(1); movement::start(movement::Type::DIVE,4,0,0,0,2,0,1);
    tick(1.1f); movement::cancel(1.1f,true);
    assert(movement::outcome()==MoveOutcome::CANCELLED);
    assert(fabsf(tick(1.1f).depth_target-1.1f)<1e-6f);
    movement::enter(1); movement::start(movement::Type::FWD,2,.2f,0,0,3,0,1);
    tick(1.0f); movement::cancel(1.0f,true,MoveOutcome::FAILED);
    assert(movement::outcome()==MoveOutcome::FAILED);

    using mav_stream::Snap; using mav_stream::updateMove;
    Snap s; s.control_valid=true; s.mode=(uint8_t)FlightMode::AUTO;
    s.mv_seq=21; s.mv_done_seq=21; s.mv_done_outcome=MoveOutcome::TIMED_OUT;
    s.mv_src_sys=255; s.mv_src_comp=190;
    updateMove(s,1000);
    assert(ack().result==MAV_RESULT_FAILED && ack().result_param2==SROT_MOVE_DETAIL_TIMED_OUT);
    sent.clear();
    s.mv_seq=22; s.mv_active=true; updateMove(s,1500); sent.clear();
    s.control_valid=false; s.mv_active=false; updateMove(s,2000); assert(sent.empty());
    s.control_valid=true; s.mv_done_outcome=MoveOutcome::REACHED; // result belongs to 21
    updateMove(s,2400); assert(ack().result==MAV_RESULT_IN_PROGRESS); sent.clear();
    s.mv_done_seq=22; s.mv_done_outcome=MoveOutcome::TIMED_OUT;
    accept_tx=false; updateMove(s,2500); assert(sent.empty());
    s.mv_seq=23; s.mv_active=true; s.mv_src_sys=42; s.mv_src_comp=195;
    s.mv_done_seq=23; s.mv_done_outcome=MoveOutcome::REACHED;
    accept_tx=true; updateMove(s,2600);
    assert(ack(0).result==MAV_RESULT_FAILED && ack(0).target_system==255);
    assert(ack(0).result_param2==SROT_MOVE_DETAIL_TIMED_OUT);
    assert(ack(1).result==MAV_RESULT_ACCEPTED && ack(1).target_system==42);
    assert(ack(1).result_param2==SROT_MOVE_DETAIL_REACHED);
    sent.clear(); updateMove(s,3000); assert(sent.empty()); // terminal is not repeated forever
    s.mv_seq=24; s.mv_active=true; updateMove(s,3400); sent.clear();
    s.mv_seq=25; s.mv_src_sys=43; updateMove(s,3800);
    assert(ack(0).result==MAV_RESULT_CANCELLED && ack(0).target_system==42);
    sent.clear(); s.mv_seq=26; s.mv_active=false; s.mode=(uint8_t)FlightMode::STABILIZE;
    updateMove(s,4000);
    sent.clear(); updateMove(s,4501);
    assert(ack().result==MAV_RESULT_FAILED && ack().result_param2==SROT_MOVE_DETAIL_NOT_STARTED);
#ifdef SROT_DISTANCE_CONTROL
    g_state.control.armed = true;
    g_state.control.mode = FlightMode::DEPTH_HOLD;
    g_state.control.mv_tracked_seq = g_state.control.mv_seq;
    float measured[7] = {SROT_MOVE_DIST_WIRE, -0.3f, 0.2f, 1.0f, 5, 0, 0};
    assert(command(measured)==MAV_RESULT_DENIED);
    assert(g_state.control.mode==FlightMode::DEPTH_HOLD);
    const float curves[][7] = {
        {SROT_MOVE_DIST_WIRE, 1, .2f, 1, 5, 0, 90},          // a sway leg does not turn
        {SROT_MOVE_DIST_WIRE, 1, .2f, 0, 5, 0, 361},
        {SROT_MOVE_DIST_WIRE, .3f, .2f, 0, 5, 0, 90},        // 60 deg/s: tighter than MOVE_YAW_RATE
    };
    auto& velocity = g_state.control.companion_velocity;
    const uint64_t sample_us = esp_timer_get_time();
    assert(velocity.observe(true, sample_us, sample_us, 0, -0.05f, 0.01f, 0.01f));
    for (const auto& curve : curves) {
        float params[7];
        for (int i=0; i<7; ++i) params[i] = curve[i];
        assert(command(params)==MAV_RESULT_DENIED);
    }
#ifdef SROT_FUSED_DISTANCE
    float curve[7] = {SROT_MOVE_DIST_WIRE, 2, .2f, 0, 5, 0, -90};
    assert(command(curve)==MAV_RESULT_IN_PROGRESS);
    assert(g_state.control.mv_aux==-90 && g_state.control.mv_submode==0);
    g_state.control.mode = FlightMode::DEPTH_HOLD;
    g_state.control.mv_tracked_seq = g_state.control.mv_seq;
#endif
#ifdef SROT_FUSED_DISTANCE
    const float no[][7] = {
        {SROT_MOVE_TARGET_WIRE, 1, .2f, 3, 5, 0, 7},         // turning and going aside are one or the other
        {SROT_MOVE_TARGET_WIRE, 1, .2f, 0, 5, 0, 7}, {SROT_MOVE_TARGET_WIRE, 1, .2f, 7, 5, 0, 7},
        {SROT_MOVE_TARGET_WIRE, -1, .2f, 1, 5, 0, 7}, {SROT_MOVE_TARGET_WIRE, -1, .2f, 2, 5, 0, 7},      // past it: on a line kept to it
        {SROT_MOVE_TARGET_WIRE, -3.5f, .2f, 5, 5, 0, 7}, {SROT_MOVE_TARGET_WIRE, 1, 0, 6, 5, 0, 7},
        {SROT_MOVE_TARGET_WIRE, 1, .6f, 6, 5, 0, 7}, {SROT_MOVE_TARGET_WIRE, 1, .2f, 6, 0, 0, 7},
        {SROT_MOVE_TARGET_WIRE, 1, .2f, 6, 5, 0, 256}, {SROT_MOVE_PATH_WIRE + 1, 1, .2f, 6, 5, 0, 7},
        {SROT_MOVE_PATH_WIRE, 2, .3f, 1, 60, 0, 0},          // no line on board
    };
    for (const auto& one : no) {
        float params[7];
        for (int i=0; i<7; ++i) params[i] = one[i];
        assert(command(params)==MAV_RESULT_DENIED);
    }
    float into[7] = {SROT_MOVE_TARGET_WIRE, -.4f, .5f, 5, 5, 0, 7};
    assert(command(into)==MAV_RESULT_IN_PROGRESS && g_state.control.mv_primary==-.4f);
    g_state.control.mode = FlightMode::DEPTH_HOLD;
    g_state.control.mv_tracked_seq = g_state.control.mv_seq;
    float seen[7] = {SROT_MOVE_TARGET_WIRE, 1, .2f, 6, 5, 0, 7};
    assert(command(seen)==MAV_RESULT_IN_PROGRESS);
    assert(g_state.control.mv_type==uint8_t(movement::Type::TARGET) && g_state.control.mv_aux==7 && g_state.control.mv_submode==6);
    g_state.control.mode = FlightMode::DEPTH_HOLD;
    g_state.control.mv_tracked_seq = g_state.control.mv_seq;
#endif
#ifdef SROT_FUSED_DISTANCE
    {   // A line goes up over the mission protocol, and only that line is swum, by the control task to its end.
        const int32_t x[2] = {10000, 20000}, y[2] = {0, 5000};
        const float z[2] = {1.2f, NAN}, bow[2] = {30, NAN}, slow[2] = {0, .2f};
        const auto upload = [&](uint8_t frame) {
            mavlink_message_t m;
            mavlink_msg_mission_count_pack(255, 191, &m, MAV_SYSTEM_ID, MAV_COMPONENT_ID, 2, MAV_MISSION_TYPE_MISSION, 0);
            assert(mission::handle(m));
            for (uint16_t i = 0; i < 2; ++i) {
                mavlink_msg_mission_item_int_pack(255, 191, &m, MAV_SYSTEM_ID, MAV_COMPONENT_ID, i, frame, MAV_CMD_NAV_WAYPOINT, 0, 1, 0, slow[i], 0,
                                                  bow[i], x[i], y[i], z[i], MAV_MISSION_TYPE_MISSION);
                assert(mission::handle(m));
            }
            assert(mission::count() == 2);
        };
        int64_t sum = 0;                                    // as docs/TRAJECTORY.md has it
        for (int i = 0; i < 2; ++i) sum += (i + 1) * (int64_t(x[i]) + 3 * int64_t(y[i]) + 5 * (std::isnan(z[i]) ? 999999 : lroundf(1000 * z[i])) + 7 * (std::isnan(bow[i]) ? 999999 : lroundf(100 * bow[i])) + 11 * lroundf(1000 * slow[i]));
        float path[7] = {SROT_MOVE_PATH_WIRE, 2, .3f, 5, 60, 0, float(sum % 65521)};
        upload(MAV_FRAME_LOCAL_NED);
        assert(command(path) == MAV_RESULT_DENIED);         // another frame
        upload(MAV_FRAME_LOCAL_FRD);
        for (int wrong : {1, 2, 3, 6}) {
            float other[7]; memcpy(other, path, sizeof other);
            other[wrong] = wrong == 1 ? 1 : wrong == 2 ? .6f : wrong == 3 ? 3 : other[6] + 1;
            assert(command(other) == MAV_RESULT_DENIED);
        }
        assert(command(path) == MAV_RESULT_IN_PROGRESS);
        assert(g_state.control.mv_type == uint8_t(movement::Type::PATH) && g_state.control.mv_submode == 5 && g_state.control.mv_primary == 2);
        path_leg::Points got;
        assert(mission::path(2, uint32_t(sum % 65521), &got) && got.n == 2 && got.ahead[1] == 2.0f && got.right[1] == .5f && got.depth[0] == 1.2f && std::isnan(got.depth[1]) && std::isnan(got.heading[1]) && got.speed[1] == .2f);
        g_state.control.mode = FlightMode::DEPTH_HOLD;
        g_state.control.mv_tracked_seq = g_state.control.mv_seq;
    }
#endif
    assert(command(measured)==MAV_RESULT_IN_PROGRESS);
    assert(g_state.control.mv_aux==0 && g_state.control.mv_submode==1);
    assert(g_state.control.mode==FlightMode::AUTO);
    movement::enter(1.0f);
    movement::setDistanceSample(velocity, sample_us);
#ifdef SROT_FUSED_DISTANCE
    movement::setDistancePose({sample_us,sample_us,0,0,0,0,0,0,pose_generation});
#endif
    movement::start(movement::Type::DIST, -0.3f, 0.2f, 1, 0, 5, 0, 1);
    const auto active = tick(1.0f);
    assert(active.fwd==0 && active.lat<0);
#ifdef SROT_FUSED_DISTANCE
    ++pose_generation;
#else
    movement::setDistanceSample(velocity, sample_us + 400000);
#endif
    const auto expired = tick(1.0f);
    assert(expired.fwd==0 && expired.lat==0);
    tick(1.0f);
    assert(movement::outcome()==MoveOutcome::VELOCITY_LOST);
#ifdef SROT_FUSED_DISTANCE
    // A leg that ends early says which of its reasons it was, inside the 50 bytes of a STATUSTEXT.
    assert(mav_stream::said.rfind("DIST lost: no attitude, known to ", 0) == 0);
    using Loss = fused_distance::Leg::Loss;
    std::vector<std::string> names;
    for (Loss why : {Loss::POSE, Loss::HEADING, Loss::CAMERA_GAP, Loss::UNCERTAINTY, Loss::CONTROLLER, Loss::TILT}) {
        const std::string name = fused_distance::lossName(why);
        assert(name != "unknown" && std::string("DIST lost: " + name + ", known to 999 mm").size() <= 50);
        for (const auto& other : names) assert(name != other);
        names.push_back(name);
    }
#endif
    sent.clear(); s.mv_seq=27; s.mv_done_seq=27;
    s.mv_done_outcome=movement::outcome();
    updateMove(s,5000);
    assert(ack().result==MAV_RESULT_FAILED && ack().result_param2==SROT_MOVE_DETAIL_VELOCITY_LOST);
#else
    float measured[7] = {SROT_MOVE_DIST_WIRE, -0.3f, 0.2f, 1.0f, 5, 0, 0};
    assert(command(measured)==MAV_RESULT_DENIED);
#endif
    sent.clear(); s.mv_seq=28; s.mv_done_seq=28; s.mv_done_outcome=MoveOutcome::FAILED;
    s.mv_src_sys=255; s.mv_src_comp=190; s.mode=(uint8_t)FlightMode::AUTO;
    updateMove(s,5500);
    assert(ack().result==MAV_RESULT_FAILED && ack().result_param2==0);
    // ARC requests a physical yaw rate for both signs, independent of stick expo.
    g_params.rat_yaw_p = 1;
    g_params.pilot_expo = 1;
    for (float sign : {-1.0f, 1.0f}) {
        movement::enter(1);
        movement::start(movement::Type::ARC, 1, .2f, 0, sign * 4, 2, 0, 1);
        const auto arc = tick(1);
        assert(fabsf(arc.yaw_rate_rad_s - sign * .06981317f) < 1e-2f);      // and what it is behind by after one tick
        attitude::reset();
        float roll, pitch, yaw;
        attitude::stabilize(0, 0, 0, 0, 0, 0, 0, 0, 0, .02f, roll, pitch, yaw,
                            arc.yaw_rate_rad_s);
        assert(fabsf(yaw - arc.yaw_rate_rad_s) < 1e-6f);
    }
    const float limits[][7] = {
        {0, 0, 0, 0, 0, 0, 0}, {0, 600, 1, 0, 600, 0, 0},
        {4, -360, 0, 0, 600, 0, 0}, {4, 360, 360, 1, 600, 0, 0},
        {5, 0, 1, 0, 600, 0, 0}, {5, 10, 0, 0, 600, 0, 0},
        {7, 600, 0, 0, 600, 0, 0}, {8, 150, 0, 0, 600, 0, 0},
        {9, 600, 1, -360, 600, 0, 0}
    };
    for (const auto& request : limits) {
        auto& control = g_state.control;
        control.armed = true;
        control.mv_tracked_seq = control.mv_seq;
        const uint32_t previous_seq = control.mv_seq;
        float params[7];
        for (int i=0; i<7; ++i) params[i] = request[i];
        assert(command(params) == MAV_RESULT_IN_PROGRESS);
        assert(control.mv_seq == previous_seq + 1);
    }
    // A new move displaced before start must not inherit an earlier success.
    sent.clear();
    s.mv_seq = 500;
    s.mv_running_seq = 0;
    s.mv_displaced_seq = 0;
    s.mv_done_seq = 28;
    s.mv_done_outcome = MoveOutcome::REACHED;
    s.mv_retired_seq = 0;
    s.mode = (uint8_t)FlightMode::SURFACE;
    updateMove(s, 10000);
    sent.clear();
    updateMove(s, 10501);
    assert(ack().result == MAV_RESULT_FAILED && ack().result_param2 == SROT_MOVE_DETAIL_NOT_STARTED);
#ifdef SROT_FUSED_DISTANCE
    checkMovesHoldTheirPoint();
    checkFlightToASeenThing();
    checkLegsInACurrent();
    checkMovesKeepTheHeldHeading();
    checkALineThatClimbs();
#endif
    puts("movement: command bounds, heartbeat lock scope, snapshot validity, reached/timeout/cancel, stopped depth goal, sequence/TX retries, signed ARC and full relative turns");
}
