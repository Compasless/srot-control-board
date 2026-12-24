#include <cassert>
#include <cmath>
#include "control/attitude_control.h"
#include "control/icm_control_sample.h"
#include "control/inertial_attitude.h"
#include "control/rpm_notch.h"
#include "control/pid.h"
#include "comms/params.h"

using inertial::ArmState;

Params g_params{};
using rotation::Quaternion;
using rotation::Vector;

static void verifyFeedbackHistory() {
    using icm_control_sample::RateSample;
    constexpr float tick = .002f;
    constexpr uint32_t start = 0xffffdb00u; // Replay across the micros() wrap.
    const RateSample firstTwo[]{
        {{.25f,0,0}, start+4500u},
        {{-.23f,0,0}, start+9900u},
    };
    const uint32_t last = start+15200u;

    g_params = Params{};
    g_params.rat_rll_d = .02f;
    g_params.rat_rll_fltd = 30;
    g_params.rat_rll_smax = 4;
    auto begin = [&] {
        attitude::reset();
        attitude::setMeasurement({}, start);
        attitude::rateAxis(0, 0, 0, tick);
    };
    begin();
    for (const auto& sample : firstTwo) {
        attitude::setMeasurement({}, sample.stamp_us);
        attitude::rateAxis(0, 0, sample.rates.x, tick);
    }
    attitude::setMeasurement({}, last);
    const float individual = attitude::rateAxis(0, 0, .08f, tick);
    const float scale = attitude::rateFeedbackScale().x;
    assert(scale < 1);
    begin();
    attitude::setMeasurement({}, last, nullptr, firstTwo, 2);
    const float batched = attitude::rateAxis(0, 0, .08f, tick);
    assert(std::fabs(batched-individual) < 1e-6f && attitude::rateFeedbackScale().x == scale);
    // A held stamp cannot replay the batch or differentiate a changed value.
    attitude::setMeasurement({}, last, nullptr, firstTwo, 2);
    assert(attitude::rateAxis(0, 0, .08f, tick) == batched);
    begin();
    attitude::setMeasurement({}, last);
    const float skipped = attitude::rateAxis(0, 0, .08f, tick);
    assert(std::fabs(skipped-individual) > .01f && attitude::rateFeedbackScale().x == 1);

    g_params.rat_rll_i = .5f;
    g_params.rat_rll_imax = 1;
    g_params.rat_rll_fltt = 0;
    begin();
    attitude::setMeasurement({}, last, nullptr, firstTwo, 2);
    attitude::rateAxis(0, .5f, .08f, tick);
    assert(std::fabs(attitude::rateIntegralOutput(0) - .5f*(.5f-.08f)*tick) < 1e-7f);
    const float integral = attitude::rateIntegralOutput(0);
    attitude::resetRateMeasurement();
    attitude::setMeasurement({}, last+5000);
    assert(std::fabs(attitude::rateAxis(0, .08f, .08f, tick)-integral) < 1e-6f);
    assert(attitude::rateFeedbackScale().x == 1);
    g_params = Params{};
    attitude::reset();
}

static void verifyFeedbackLimits() {
    PID capped;
    capped.setGains(.8f,0,0);
    capped.setFeedbackLimits(0,.2f);
    assert(std::fabs(capped.update(1,0,.002f,.25f,1000) - .45f) < 1e-6f);
    assert(std::fabs(capped.update(-1,0,.002f,-.25f,6000) + .45f) < 1e-6f);
    assert(std::fabs(capped.feedbackScale() - .25f) < 1e-6f);

    PID limited;
    limited.setGains(.8f,0,0);
    limited.setFeedbackLimits(4,0);
    limited.update(0,0,.002f,0,10000);
    limited.update(0,1,.002f,0,15000); // sharp one-sided measurement step
    assert(limited.feedbackScale() == 1);
    assert(limited.update(.6f,1,.002f,0,15000) < 0);
    assert(limited.feedbackScale() == 1); // target motion and duplicate stamp
    limited.reset();

    constexpr float tau = 2.f * float(M_PI);
    float slowBefore = 0, slowAfter = 0, fastBefore = 0, fastAfter = 0;
    constexpr unsigned samples = 1000;
    for (unsigned i = 0; i < samples; ++i) {
        const float t = i * .005f;
        const float slow = sinf(tau * 2 * t);
        const float fast = sinf(tau * 40 * t);
        const float gyro = .2f * slow + .22f * fast;
        const auto stamp = 20000 + 5000 * i;
        const float out = limited.update(0,gyro,.002f,0,stamp);
        const float base = -.8f * gyro;
        assert(limited.update(0,gyro,.002f,0,stamp) == out);
        if (i < 200) continue;
        slowBefore += base * slow;
        slowAfter += out * slow;
        fastBefore += base * fast;
        fastAfter += out * fast;
    }
    assert(slowAfter / slowBefore > .9f);
    assert(fastAfter / fastBefore < .35f);
    assert(limited.feedbackScale() < .35f);

    // A missing gyro interval drops stale slew evidence. So does disabling
    // and then re-enabling SMAX while the PID is otherwise still active.
    const uint32_t afterGap = 20000 + samples * 5000 + 25000;
    assert(std::fabs(limited.update(0,.25f,.002f,0,afterGap)+.2f) < 1e-6f);
    assert(limited.feedbackScale() == 1);
    limited.setFeedbackLimits(0,0);
    limited.update(0,-.25f,.002f,0,afterGap+5000);
    limited.setFeedbackLimits(4,0);
    assert(std::fabs(limited.update(0,.25f,.002f,0,afterGap+10000)+.2f) < 1e-6f);
    assert(limited.feedbackScale() == 1);
}

static void verifyEnabledFeedbackInAcro() {
    g_params = Params{};
    // Gains high enough for the 40 Hz vibration to reach the P+D bound: this
    // exercises the limiter, not the default tune (the flown roll P is 0.035).
    g_params.rat_rll_p = .135f;
    g_params.rat_rll_i = .09f;
    g_params.rat_rll_imax = .444f;
    g_params.rat_rll_d = .0036f;
    g_params.rat_rll_fltt = g_params.rat_rll_fltd = 30.f;
    g_params.rat_rll_smax = DEF_ICM_RATE_SMAX;
    g_params.rat_rll_pdmx = DEF_ICM_RATE_PDMX;
    constexpr unsigned count = 1200, warmup = 200;
    constexpr float tau = 2.f * float(M_PI);
    float slow[2]{}, worstScale[2]{1,1};

    for (unsigned phase = 0; phase < 2; ++phase) {
        attitude::reset();
        uint32_t stamp = 100000;
        for (unsigned i = 0; i < count; ++i) {
            // Alternate two skewed intervals so the derivative and protection
            // must follow the sample clock, independent of control call time.
            stamp += i % 2 ? 5600 : 4400;
            const float seconds = (stamp-100000)*1e-6f;
            const float motion = sinf(tau*2*seconds);
            const float vibration = sinf(tau*40*seconds);
            const float gyro = .2f * motion + (phase ? .22f * vibration : 0);
            attitude::setMeasurement({}, stamp);
            float torque, pitch, yaw;
            attitude::acro(0,0,0,gyro,0,0,.005f,torque,pitch,yaw);
            const float scale = attitude::rateFeedbackScale().x;
            worstScale[phase] = fminf(worstScale[phase],scale);
            if (i >= warmup) {
                slow[phase] += torque * motion;
            }
        }
    }
    assert(worstScale[0] == 1 && worstScale[1] < .3f);
    assert(fabsf(slow[1] / slow[0]) > .9f);

    // Exercise the production PDMX value on a fast feedback transient.
    attitude::reset();
    attitude::setMeasurement({},7000000);
    float torque, pitch, yaw;
    attitude::acro(0,0,0,0,0,0,.002f,torque,pitch,yaw);
    attitude::setMeasurement({},7005000);
    attitude::acro(0,0,0,8,0,0,.002f,torque,pitch,yaw);
    assert(attitude::rateFeedbackScale().x < 1 && torque >= -1.0f);
    g_params = Params{};
    attitude::reset();
}

static void verifyAngleBraking() {
    constexpr float gain = 6.f;
    constexpr float accel = 3.f;
    constexpr float transition = accel/(gain*gain);
    constexpr float step = transition/12;
    g_params = Params{};
    g_params.ang_rll_p = g_params.ang_pit_p = g_params.ang_yaw_p = gain;
    for (const Vector axis : {Vector{1,0,0}, Vector{0,1,0}, Vector{0,0,1}}) {
        for (const float direction : {-1.f, 1.f}) {
            float previous = 0;
            for (unsigned point = 1; point <= 36; ++point) {
                const auto pose = Quaternion::fromVector(axis*(-direction*step*point));
                attitude::reset();
                attitude::holdYaw(0);
                attitude::setMeasurement(pose, 100000);
                Vector torque, shaped;
                for (unsigned tick = 0; tick < 300; ++tick) {
                    attitude::stabilize(0,0,0,0,0,0,0,0,0,.002f,torque.x,torque.y,torque.z);
                }
                assert(attitude::trackingTarget(shaped));
                const float rate = direction*shaped.dot(axis);
                assert(rate > previous && (shaped-axis*(direction*rate)).norm() < 1e-5f);
                if (point <= 12) assert(std::fabs(rate-gain*step*point) < 1e-5f);

                // If the vehicle tracks the target, rate squared divided by two
                // is the angular braking energy per unit inertia. Its slope in
                // angle is the deceleration requested by the outer-loop curve.
                const float impliedDeceleration = (rate*rate-previous*previous)/(2*step);
                assert(impliedDeceleration <= accel+.002f);
                if (point > 12) assert(impliedDeceleration >= accel-.002f);
                previous = rate;
            }
        }
    }
    g_params = Params{};
    attitude::reset();
}

static void verifyShapedModelFeedforward() {
    g_params = Params{};
    g_params.atc_drag_yaw = .25f;
    g_params.xc_yaw2rll = .4f;
    g_params.xc_yaw2pit = -.3f;
    attitude::reset();
    attitude::setMeasurement({}, 8000);
    float roll, pitch, yaw;
    attitude::acro(0,0,1,0,0,2,.002f,roll,pitch,yaw);
    Vector shaped;
    assert(attitude::trackingTarget(shaped) && shaped.z > 0 && shaped.z < .01f);
    assert(fabsf(roll-.4f*shaped.z) < 1e-6f && fabsf(pitch+.3f*shaped.z) < 1e-6f);
    assert(fabsf(yaw-.25f*shaped.z*shaped.z) < 1e-6f);
    const auto& trace = attitude::controlTrace();
    assert(isnan(trace.angle[0]) && trace.rates[2] == shaped.z);
    assert(trace.output[0] == roll && trace.output[1] == pitch && trace.output[2] == yaw);
    attitude::setMeasurement({}, 10000);
    assert(isnan(trace.output[0]) && isnan(trace.rates[2]));
    attitude::holdYaw(.3f);
    attitude::stabilize(.2f,-.2f,0,0,0,0,0,0,0,.002f,roll,pitch,yaw);
    assert(trace.angle[0]>0 && trace.angle[1]<0 && fabsf(trace.angle[2]-.3f)<1e-5f);
    attitude::setMeasurement({}, 12000);
    attitude::stabilize(0,0,1,0,0,0,0,0,0,.002f,roll,pitch,yaw);
    assert(isnan(trace.angle[2]) && isfinite(trace.rates[2]));
    g_params = Params{};
    attitude::reset();
}

static void verifyBiasSeedWithVibration() {
    const Vector gravity{0,0,-inertial::Attitude::gravity};
    const Vector bias{.007f,-.011f,-.0045f};
    for (unsigned kind = 0; kind < 5; ++kind) {
        inertial::Attitude estimator;
        for (unsigned i = 0; i < 480; ++i) {
            const uint32_t stamp = 100000 + 5000*i;
            const float t = .005f*i;
            const float wave = sinf(float(2*M_PI)*40.41f*t);
            const Vector vibration{.045f*wave,.011f*wave,.0006f*wave};
            Vector gyro = bias + vibration;
            Quaternion reference;
            if (kind == 1) { // A real slow yaw, including a wrapped quaternion sign.
                gyro = gyro + Vector{0,0,.035f};
                reference = Quaternion::fromVector({0,0,.035f*t});
            } else if (kind == 2) { // A large constant reading exceeds the bias bound.
                gyro = {.06f,0,0};
            } else if (kind == 3) { // Broadband disturbance exceeds the window scatter bound.
                gyro = {i % 2 ? -.066f : .066f,0,0};
            } else if (kind == 4 && i % 170 == 150) { // A small average hides repeated motion spikes.
                gyro = {.15f,0,0};
            }
            if (i % 2) reference = {-reference.w, reference.v*(-1)};
            const bool ready = estimator.advance(stamp,gyro,gravity,stamp,reference,ArmState::Disarmed,true);
            if (kind != 0 || i < 199) assert(!ready);
            if (kind == 0 && i == 199) {
                assert(ready && estimator.referenceFresh(stamp));
                assert((gyro-estimator.rate()-bias).norm() < .001f);
            }
        }
    }
}

// A hull held in the water never lies still for a second (the pool log of 2026-12-15: 4.6 deg/s
// rms in roll, 3 in pitch and yaw). A board that loses its attitude there must find it again
// without being lifted out, and must refuse a gyro that does not agree with the reference.
static void verifySeedInMovingWater() {
    const Vector bias{.012f,-.008f,.015f};
    const Vector down{0,0,1};
    enum { Water, Still, Armed, Wandering, Violent, Off };
    for (unsigned variant = Water; variant <= Off; ++variant) {
        inertial::Attitude f;
        Quaternion truth = Quaternion::fromEuler(.02f,.09f,1.f), ref = truth;
        uint32_t t = 400000, refStamp = t, seededAt = 0;
        unsigned noise = 1;
        const auto random = [&] { noise = noise*1103515245u+12345u; return ((noise>>16)&0x7fff)/16384.f-1.f; };
        for (unsigned i = 0; i < 500*12 && !seededAt; ++i, t += 2000) {
            const float s = i*.002f, k = variant == Still ? 0 : variant == Violent ? 9 : 1;
            const Vector rate{k*.113f*sinf(4.2f*s), k*.055f*sinf(2.9f*s+1), k*.06f*sinf(1.7f*s+2)};
            truth = (truth*Quaternion::fromVector(rate*.002f)).normalized();
            if (i % 5 == 0) {                    // the BNO: 100 Hz, 3 ms old, a tenth of a degree of noise
                ref = (truth*Quaternion::fromVector(rate*-.003f+
                       Vector{random(),random(),random()}*.002f)).normalized();
                refStamp = t;
            }
            Vector drift = bias;
            if (variant == Wandering) drift = drift+Vector{.03f*sinf(1.3f*s),0,0};
            if (variant == Off) drift = Vector{.09f,0,0};
            f.advance(t, rate+drift, truth.inverse().rotate(down)*-inertial::Attitude::gravity, refStamp, ref,
                      variant == Armed ? ArmState::Armed : ArmState::Disarmed, variant != Armed);
            if (f.fresh(t)) seededAt = i+1;
        }
        const bool expected = variant == Water || variant == Still;
        assert(bool(seededAt) == expected);
        if (variant == Still) assert(seededAt <= 505);       // the still second is as quick as it was
        if (variant != Water) continue;
        assert(seededAt < 500*6 && (f.bias()-bias).norm() < .004f);
        assert(rotation::tiltError(f.attitude(), truth).norm() < .02f);
        // The heading reference locks and north moves: the attitude turns with it and is never lost.
        const uint32_t generation = f.generation();
        const float before = f.attitude().euler().z;
        f.turnHeading(-2.5f);
        const Quaternion north = Quaternion::fromVector({0,0,-2.5f});
        assert(f.generation() != generation && f.fresh(t));
        for (unsigned i = 0; i < 1000; ++i, t += 2000) {
            assert(f.advance(t, bias, truth.inverse().rotate(down)*-inertial::Attitude::gravity, t,
                             (north*truth).normalized(), ArmState::Disarmed, true));
        }
        assert(std::fabs(std::remainder(f.attitude().euler().z-before+2.5f, 2*float(M_PI))) < .02f);
        assert(rotation::tiltError(f.attitude(), truth).norm() < .02f);
    }
}

// Truth test for bias tracking: the reference is the true attitude, the ICM reads the
// true rate plus its seed bias plus a ramp (a warming hull), five minutes of turns.
struct TrackResult { float yaw, tilt, biasZ; };
static TrackResult trackRun(float tau, float rampZ, float rampX, float refDriftZ = 0) {
    inertial::Attitude f;
    f.setBiasTau(tau);
    const Vector seed{.004f,-.003f,.006f};
    const Vector gravityUp{0,0,-inertial::Attitude::gravity};
    Quaternion truth{1,{0,0,0}};
    uint32_t t = 100000;
    // Disarmed and still: the seed.
    for (unsigned i = 0; i < 300; ++i, t += 5000)
        f.advance(t, seed, gravityUp, t, truth, ArmState::Disarmed, true);
    assert(f.fresh(t));
    float worstYaw = 0, worstTilt = 0;
    const unsigned steps = 300*200;
    for (unsigned i = 0; i < steps; ++i, t += 5000) {
        const float s = i*.005f;
        const Vector rate{.05f*std::sin(.7f*s), .04f*std::cos(.5f*s), .3f*std::sin(.11f*s)};
        truth = (truth*Quaternion::fromVector(rate*.005f)).normalized();
        const float frac = float(i)/steps;
        const Vector drift{rampX*frac, 0, rampZ*frac};
        const Vector accel = truth.inverse().rotate(gravityUp);
        // The BNO reports every 10 ms.
        const uint32_t refStamp = (i % 2) ? t-5000 : t;
        static Quaternion lastRef{1,{0,0,0}};
        if (!(i % 2)) lastRef = (Quaternion::fromVector({0, 0, refDriftZ*i*.005f})*truth).normalized();
        f.advance(t, rate+seed+drift, accel, refStamp, lastRef, ArmState::Armed, false);
        if (i > steps*3/4) {
            const Vector e = (f.attitude().inverse()*truth).shortestVector();
            const float yaw = std::fabs(e.z), tilt = std::sqrt(e.x*e.x+e.y*e.y);
            if (yaw > worstYaw) worstYaw = yaw;
            if (tilt > worstTilt) worstTilt = tilt;
        }
    }
    return {worstYaw, worstTilt, f.biasChange().z};
}

static void verifyBiasTracking() {
    // 0.3 deg/s of yaw-bias drift over the run, 0.15 deg/s on roll.
    const auto held = trackRun(0, .005f, .0025f);
    const auto tracked = trackRun(60, .005f, .0025f);
    std::printf("bias tracking: last-quarter worst yaw %.2f deg held, %.2f tracked; tilt %.3f, %.3f deg; tracked bias change %.4f of .005 rad/s\n",
                held.yaw*57.3f, tracked.yaw*57.3f, held.tilt*57.3f, tracked.tilt*57.3f, tracked.biasZ);
    assert(held.yaw > 10/57.3f);                  // the frozen seed walks heading away
    assert(tracked.yaw < held.yaw*.1f);           // tracking holds it to a tenth
    assert(tracked.tilt <= held.tilt*1.05f+1e-4f);
    assert(tracked.biasZ > .003f && tracked.biasZ < .006f);
    assert(tracked.yaw < 1.5f/57.3f);
    // The BNO's own heading drifts (0.5 deg/min here): tracking follows it, so the heading
    // is as good as the reference's, still far better than the frozen seed.
    const auto refDrifting = trackRun(60, .005f, .0025f, .5f/57.3f/60);
    std::printf("bias tracking with the reference drifting 0.5 deg/min: worst yaw %.2f deg (reference drifted %.2f)\n",
                refDrifting.yaw*57.3f, .5f*5);
    assert(refDrifting.yaw < (.5f*5+1.5f)/57.3f);
    // No drift: tracking costs nothing.
    const auto still = trackRun(0, 0, 0), stillTracked = trackRun(60, 0, 0);
    assert(stillTracked.yaw <= still.yaw+.2f/57.3f && stillTracked.tilt <= still.tilt+.05f/57.3f);
    std::puts("bias tracking: a warming gyro's drift followed in every axis, harmless without drift PASS");
}

int main() {
    verifyFeedbackHistory();
    verifyFeedbackLimits();
    verifyEnabledFeedbackInAcro();
    verifyAngleBraking();
    verifyShapedModelFeedforward();
    verifyBiasSeedWithVibration();
    verifySeedInMovingWater();
    verifyBiasTracking();
    // Quaternion sign ambiguity and coupled tilt/yaw at a steep pitch.
    const Quaternion attitude = Quaternion::fromEuler(.2f,.9f,3.13f);
    const Quaternion target = Quaternion::fromEuler(-.3f,.6f,-3.13f);
    const Vector error = (attitude.inverse()*target).shortestVector();
    const Vector opposite = (attitude.inverse()*Quaternion{-target.w,target.v*(-1)}).shortestVector();
    assert((error-opposite).norm() < 1e-5f);
    const auto tilt = rotation::tiltError(attitude, target);
    const auto corrected = attitude*Quaternion::fromVector(tilt);
    const Vector down{0,0,1};
    assert((corrected.inverse().rotate(down)-target.inverse().rotate(down)).norm() < 1e-5f);

    inertial::Attitude filter;
    uint32_t stamp = 100000;
    const Vector force{0,0,-inertial::Attitude::gravity};
    const Vector bias{.01f,-.02f,.005f};
    for (unsigned i=0; i<300; ++i, stamp+=5000)
        assert(!filter.advance(stamp,bias,force*(-1),stamp,{},ArmState::Disarmed,true));
    for (unsigned i=0; i<201; ++i, stamp+=5000)
        filter.advance(stamp,bias,force,stamp,{},ArmState::Disarmed,true);
    assert(filter.fresh(stamp) && filter.rate().norm() < 1e-5f && filter.linear().norm() < 1e-5f);
    for (unsigned i=0; i<100; ++i, stamp+=5000) {
        // A mismatch in the BNO relative yaw carries zero yaw authority.
        assert(filter.advance(stamp,bias+Vector{0,0,.4f},force,stamp,
                              Quaternion::fromEuler(0,0,-1),ArmState::Armed,false));
    }
    assert(std::fabs(filter.attitude().euler().z-(.4f*.005f*99.5f)) < 1e-4f);
    for (unsigned i=0; i<800; ++i, stamp+=5000) {
        // Four seconds of yaw with a valid tilt reference keeps the estimate live.
        assert(filter.advance(stamp,bias+Vector{0,0,.8f},force,stamp,{},ArmState::Armed,false));
    }
    assert(filter.fresh(stamp-5000));
    assert(!filter.fresh(stamp+20000));
    const uint32_t generation = filter.generation();
    assert(!filter.advance(stamp+30000,bias,force,stamp+30000,{},ArmState::Armed,true));
    assert(filter.generation() != generation);
    for (unsigned i=0; i<220; ++i, stamp+=5000)
        assert(!filter.advance(stamp+35000,bias,force,stamp+35000,{},ArmState::Armed,true));

    // BNO reports arriving just after the ICM edge cause no false missing
    // reference while the preceding report is within its freshness window.
    inertial::Attitude skewed;
    inertial::Attitude resetRef;
    uint32_t bnoStamp = 99500;
    stamp = 100000;
    for (unsigned i = 0; i < 200; ++i, stamp += 5000) {
        if (i % 2) bnoStamp = stamp + 1500;
        skewed.advance(stamp, bias, force, bnoStamp, {}, ArmState::Disarmed, true);
        if (i < 199) resetRef.advance(stamp, bias, force, bnoStamp, {}, ArmState::Disarmed, true);
    }
    assert(skewed.fresh(stamp) && skewed.referenceFresh(stamp));
    assert(skewed.rate().norm() < 1e-5f);
    assert(!resetRef.advance(stamp-5000, bias, force, 0, {}, ArmState::Disarmed, true));
    assert(!resetRef.advance(stamp, bias, force, stamp+500, {}, ArmState::Disarmed, true));
    assert(!resetRef.fresh(stamp));

    // At 500 Hz the seed still spans one second: not ready on its 200th sample
    // (0.4 s), ready by its 500th, with the bias averaged over all of them.
    {
        inertial::Attitude fast;
        uint32_t t = 300000;
        unsigned seededAt = 0;
        for (unsigned i = 0; i < 600 && !seededAt; ++i, t += 2000) {
            fast.advance(t, bias, force, t, {}, ArmState::Disarmed, true);
            if (fast.fresh(t)) seededAt = i + 1;
        }
        assert(seededAt > 450 && seededAt <= 500);
        assert(fast.rate().norm() < 1e-5f);
    }

    // Short BNO pauses leave the continuous ICM stillness window intact.
    // A stale reference cannot seed, and long pauses and disagreements clear it.
    for (unsigned variant = 0; variant < 3; ++variant) {
        inertial::Attitude bursty;
        stamp = 200000;
        uint32_t ref = stamp;
        for (unsigned i = 0; i < 200; ++i, stamp += 5000) {
            if (i % 19 == 0) ref = stamp;
            if (variant == 1 && i >= 171) ref = stamp-(i-171)*5000;
            const Quaternion q = variant == 2 && i == 190
                ? Quaternion::fromEuler(.4f,0,0) : Quaternion{};
            assert(!bursty.advance(stamp,bias,force,ref,q,ArmState::Disarmed,true));
        }
        const bool seeded = bursty.advance(stamp,bias,force,stamp,{},ArmState::Disarmed,true);
        assert(seeded == (variant == 0));
        assert(bursty.referenceFresh(stamp) == seeded);
    }

    // A short arm-snapshot miss pauses bias accumulation. No sample taken
    // during that pause can contribute to the bias or complete a seed.
    for (unsigned variant = 0; variant < 3; ++variant) {
        inertial::Attitude gated;
        stamp = 100000;
        for (unsigned i = 0; i < 199; ++i, stamp += 5000) {
            assert(!gated.advance(stamp, bias, force, stamp, {}, ArmState::Disarmed, true));
        }
        const auto duringGap = variant == 2 ? ArmState::Armed : ArmState::Unknown;
        const unsigned intervals = variant == 1 ? 4 : 2;
        for (unsigned i = 0; i < intervals; ++i, stamp += 5000) {
            assert(!gated.advance(stamp, bias + Vector{.02f,0,0}, force, stamp, {}, duringGap, false));
        }
        const bool seeded = gated.advance(stamp, bias, force, stamp, {}, ArmState::Disarmed, true);
        assert(seeded == (variant == 0));
        if (seeded) assert(gated.rate().norm() < 1e-5f);
    }

    inertial::Attitude still;
    uint32_t time = 200000;
    for (unsigned i=0; i<200; ++i, time+=5000)
        still.advance(time,bias,force,time,{},ArmState::Disarmed,true);
    const auto goodGeneration = still.generation();
    // A turn pauses the tilt check for under a second: holdover starts at 500 ms, which
    // refuses arming, but the operator notice waits until 1.5 s, before tilt expires at 3 s.
    const uint32_t lastTilt = time-5000;
    assert(!still.referenceFresh(lastTilt+500000) && !still.referenceOverdue(lastTilt+500000));
    assert(!still.referenceOverdue(lastTilt+1400000) && still.referenceOverdue(lastTilt+1500000));
    auto thrust = still;
    auto shock = still;
    auto expired = still;
    // This steady force could be a tilt or translation. The holdover may make
    // a small tilt correction, bounded independently of the outage duration.
    const Vector tilted = Quaternion::fromEuler(.05f,0,0).inverse().rotate(force);
    const uint32_t heldRefStamp = time-5000;
    for (unsigned i=0; i<1000; ++i, time+=5000) {
        assert(still.advance(time,bias,tilted,heldRefStamp,{},ArmState::Armed,true));
        if (i < 599) {
            assert(thrust.advance(time,bias,tilted,0,{},ArmState::Armed,false));
        } else {
            assert(!thrust.advance(time,bias,tilted,0,{},ArmState::Armed,false));
        }
        if (i < 800) assert(shock.advance(time,bias,tilted,0,{},ArmState::Armed,true));
        assert(expired.advance(time,bias,tilted,0,{},ArmState::Armed,true));
    }
    assert(!thrust.fresh(time) && thrust.generation() != goodGeneration);
    auto throttleReturns = still;
    assert(!throttleReturns.advance(time,bias,tilted,0,{},ArmState::Armed,false));
    assert(throttleReturns.generation() != goodGeneration);
    assert(still.fresh(time) && !still.referenceFresh(time));
    assert(still.attitude().euler().x > .02f && still.attitude().euler().x < .02619f);
    assert(std::fabs(still.attitude().euler().z) < 1e-6f);
    const Quaternion beforeRecovery = still.attitude();
    assert(still.advance(time,bias,force,time,Quaternion::fromEuler(0,0,2),ArmState::Armed,true));
    assert(still.referenceFresh(time) && still.generation() == goodGeneration);
    assert((beforeRecovery.inverse()*still.attitude()).shortestVector().norm() < .001f);
    const uint32_t shockStamp = time-200*5000;
    assert(!shock.advance(shockStamp,bias,force*1.2f,0,{},ArmState::Armed,true));
    assert(shock.generation() != goodGeneration);
    for (; time-heldRefStamp < 8000000; time+=5000)
        assert(expired.advance(time,bias,tilted,0,{},ArmState::Armed,true));
    assert(!expired.fresh(time));
    assert(!expired.advance(time,bias,force,time,{},ArmState::Armed,true));
    assert(expired.generation() != goodGeneration);

    PID pid;
    pid.setGains(0,0,.01f);
    pid.setFilters(0,0);
    assert(pid.update(0,0,.002f,0,1000) == 0);
    assert(std::fabs(pid.update(0,.1f,.002f,0,6000)+.2f) < 1e-5f);
    assert(std::fabs(pid.update(0,.1f,.002f,0,6000)+.2f) < 1e-5f);
    assert(pid.update(0,.5f,.002f,0,30000) == 0);

    attitude::RpmNotch notch;
    float maxResidual = 0;
    for (unsigned i=1; i<401; ++i) {
        const float vibration = std::sin(6.2831853f*40*i/200);
        const auto out = notch.update({vibration, .3f, 0}, i*5000, 40);
        if (i>200) {
            maxResidual = std::fmax(maxResidual,std::fabs(out.x));
            assert(std::fabs(out.y-.3f) < .001f);
        }
    }
    assert(maxResidual < .001f);
    for (unsigned i=401; i<441; ++i)
        notch.update({.4f,0,0},i*5000,NAN);
    assert(notch.update({.4f,0,0},441*5000,NAN).x == .4f);
    assert(notch.update({.7f,0,0},444*5000,40).x == .7f);

    attitude::RpmNotch uneven;
    uint32_t gyroTime = 100000;
    float squaredResidual = 0;
    const uint32_t intervals[] = {4200,5800,4500,5300,4900,5700};
    for (unsigned i=0; i<1200; ++i) {
        gyroTime += intervals[i%6];
        const float seconds = (gyroTime-100000)*1e-6f;
        const float pilotRate = .2f*std::sin(6.2831853f*2*seconds);
        const float vibration = std::sin(6.2831853f*40*seconds);
        const Vector filtered = uneven.update({pilotRate+vibration,.3f,0},gyroTime,40);
        assert(std::fabs(filtered.y-.3f) < .001f);
        assert(uneven.update({4,0,0},gyroTime,70).x == filtered.x);
        if (i >= 200) {
            const float remaining = filtered.x-pilotRate;
            squaredResidual += remaining*remaining;
        }
    }
    assert(std::sqrt(squaredResidual/1000) < .008f);
    // A large RPM step should fade the old centre while it is still slewing.
    for (unsigned i=0; i<40; ++i) {
        gyroTime += 5000;
        const auto output = uneven.update({.62f,0,0},gyroTime,70);
        if (i >= 25) assert(output.x == .62f);
    }

    // The measured control trace contains short edges and occasional missed
    // 5 ms slots. A 40 Hz centre remains observable over these intervals.
    attitude::RpmNotch jittered;
    const uint32_t observedIntervals[]{1700, 7800, 3200, 6500, 4900, 11300, 4950, 4800, 5000, 5500};
    uint32_t jitterStamp = 100;
    float jitterResidual = 0;
    for (unsigned i = 0; i < 1200; ++i) {
        jitterStamp += observedIntervals[i % 10];
        const float time = jitterStamp * 1e-6f;
        const float motion = .2f*std::sin(6.2831853f*2*time);
        const float vibration = std::sin(6.2831853f*40*time);
        const auto filtered = jittered.update({motion+vibration, .3f, 0}, jitterStamp, 40);
        assert(std::fabs(filtered.y-.3f) < .001f);
        if (i >= 200) {
            const float residual = filtered.x-motion;
            jitterResidual += residual*residual;
        }
    }
    assert(std::sqrt(jitterResidual/1000) < .02f);

    // One bad edge bypasses a high section while a lower section still works.
    // Prime both on normal 5 ms edges, then use one 7 ms edge where 70 Hz
    // is too close to Nyquist. The 20 Hz section must remain active.
    attitude::RpmNotch high;
    attitude::RpmNotch low;
    attitude::RpmNotchBank<2> both;
    const float testCentres[]{70, 20};
    for (uint32_t stamp = 5000; stamp <= 1000000; stamp += 5000) {
        const float sample = std::cos(6.2831853f*20*stamp*1e-6f);
        const auto afterHigh = high.update({sample, 0, 0}, stamp, 70, .2f);
        low.update(afterHigh, stamp, 20, .2f);
        both.update({sample, 0, 0}, stamp, testCentres);
    }
    const Vector step{.75f, 0, 0};
    assert(high.update(step, 1007000, 70, .2f).x == step.x);
    const auto lowAfterGap = low.update(step, 1007000, 20, .2f);
    assert(std::fabs(both.update(step, 1007000, testCentres).x-lowAfterGap.x) < 1e-6f);
    assert(std::fabs(lowAfterGap.x-step.x) > .05f);
    assert(both.update(step, 1020000, testCentres).x == step.x);

    tl_rpm_sample_t motor{1200, 4, 10000, 0, TL_ST_RPM_VALID | TL_ST_DIR_TRACKED};
    constexpr uint64_t receipt = 600000;
    assert(attitude::motorHarmonicHz(motor,receipt,receipt+39069,2,930) == 40);
    assert(attitude::motorHarmonicHz(motor,receipt,receipt+39070,2,930) == 0);
    assert(attitude::motorHarmonicHz(motor,receipt,receipt-1,2,930) == 0);
    assert(attitude::motorHarmonicHz(motor,0,receipt,2,930) == 0);
    motor.flags |= TL_ST_REVERSING;
    assert(attitude::motorHarmonicHz(motor,receipt,receipt,2,930) == 0);
    motor.flags = TL_ST_DIR_TRACKED;
    assert(attitude::motorHarmonicHz(motor,receipt,receipt,2,930) == 0);
    motor.flags = TL_ST_RPM_VALID | TL_ST_STARTING;
    assert(attitude::motorHarmonicHz(motor,receipt,receipt,2,930) == 0);

    constexpr attitude::NotchSource sourceList[]{{5,2}, {6,1}, {5,1}, {7,2}};
    constexpr attitude::NotchSource duplicates[]{{5,2}, {5,2}};
    constexpr attitude::NotchSource outOfRange[]{{9,1}};
    static_assert(attitude::validNotchSources(sourceList));
    static_assert(!attitude::validNotchSources(duplicates));
    static_assert(!attitude::validNotchSources(outOfRange));
    attitude::RpmNotchBank<4> bank;
    attitude::RpmNotchBank<2> overlapping;
    attitude::RpmNotch oneSection;
    float centres[] = {26, 44, 61, 17};
    float closeCentres[] = {44, 45};
    float bankError = 0;
    for (unsigned i = 1; i <= 1000; ++i) {
        const uint32_t sampleStamp = i*5000;
        const float phase = 6.2831853f*i/200;
        const float manoeuvre = .2f*std::sin(2*phase);
        const Vector sample{manoeuvre + .5f*std::sin(26*phase) + std::sin(44*phase) +
                            .7f*std::sin(61*phase) + .4f*std::sin(17*phase), .3f, 0};
        const auto filtered = bank.update(sample, sampleStamp, centres);
        assert(bank.update({}, sampleStamp, centres).x == filtered.x);
        assert(std::fabs(filtered.y-.3f) < .001f);
        if (i > 200) bankError += (filtered.x-manoeuvre)*(filtered.x-manoeuvre);
        // Closely spaced RPM sources share the first section.
        const auto shared = overlapping.update(sample, sampleStamp, closeCentres);
        const auto single = oneSection.update(sample, sampleStamp, 44, .2f);
        assert(std::fabs(shared.x-single.x) < 1e-6f);
    }
    assert(std::sqrt(bankError/800) < .012f);

    centres[0] = 0; // RPM expires on one ESC while the other two are still driven.
    float retained = 0, remaining = 0;
    for (unsigned i = 1001; i <= 1400; ++i) {
        const float phase = 6.2831853f*i/200;
        const auto filtered = bank.update({std::sin(44*phase)+std::sin(61*phase),
                                           std::sin(26*phase), 0}, i*5000, centres);
        if (i > 1200) {
            retained += filtered.y*std::sin(26*phase);
            remaining += filtered.x*filtered.x;
        }
    }
    assert(retained > 95 && std::sqrt(remaining/200) < .006f);
    assert(bank.update({.7f,0,0}, 1404*5000, centres).x == .7f);

    // Bound the phase and amplitude through four low, distinct notches.
    attitude::RpmNotchBank<4> lowBank;
    const float lowCentres[]{8, 10, 12, 15};
    float inPhase = 0, quadrature = 0;
    for (unsigned i = 1; i <= 1000; ++i) {
        const float phase = 6.2831853f*2*i/200;
        const float sine = std::sin(phase);
        const float filtered = lowBank.update({sine,0,0}, i*5000, lowCentres).x;
        if (i > 200) {
            inPhase += filtered*sine;
            quadrature += filtered*std::cos(phase);
        }
    }
    assert(std::hypot(inPhase, quadrature)/400 > .99f);
    assert(std::fabs(std::atan2(quadrature, inPhase)) < .17f);

    g_params.ang_rll_p = g_params.ang_pit_p = g_params.ang_yaw_p = 4;
    g_params.rat_rll_p = g_params.rat_pit_p = g_params.rat_yaw_p = 1;
    g_params.rat_rll_fltt = g_params.rat_pit_fltt = g_params.rat_yaw_fltt = 0;
    float r,p,y;
    attitude::reset();
    attitude::setMeasurement({},50000);
    Vector loggedTarget;
    assert(!attitude::trackingTarget(loggedTarget));
    attitude::stabilize(1,0,0,0,0,0,0,0,0,.002f,r,p,y);
    assert(std::fabs(r-.006f) < 1e-6f && std::fabs(p)+std::fabs(y) < 1e-6f);
    assert(attitude::trackingTarget(loggedTarget) && std::fabs(loggedTarget.x-r) < 1e-6f);
    attitude::setMeasurement({},55000);
    assert(!attitude::trackingTarget(loggedTarget));
    attitude::stabilize(1,0,0,0,0,0,0,0,0,.002f,r,p,y);
    assert(std::fabs(r-.012f) < 1e-6f);

    attitude::reset();
    assert(!attitude::trackingTarget(loggedTarget));
    attitude::setMeasurement(Quaternion::fromEuler(0,.9f,3.13f),60000);
    attitude::holdYaw(-3.13f);
    attitude::stabilize(0,1,0,0,.9f,3.13f,0,0,0,.002f,r,p,y);
    assert(r < 0 && p < 0 && y > 0);

    attitude::reset();
    const Vector filtered{.1f,-.2f,.3f};
    attitude::setMeasurement({},65000,&filtered);
    assert(std::fabs(attitude::rateAxis(0,0,.8f,.002f)+.1f) < 1e-6f);
    attitude::acro(0,0,0,0,0,0,.002f,r,p,y);
    assert(std::fabs(r+.1f)+std::fabs(p-.2f)+std::fabs(y+.3f) < 1e-6f);
    attitude::setMeasurement({},70000);
    assert(std::fabs(attitude::rateAxis(0,0,.8f,.002f)+.8f) < 1e-6f);

    uint32_t yawStamp = 80000;
    constexpr float tick = .002f;
    g_params.pilot_yaw_rate = 90;
    auto yawTick = [&](float heading, float measuredRate, float commandedRate, float yawStick = 0) {
        yawStamp += 2000;
        const auto orientation = Quaternion::fromEuler(0,0,heading);
        attitude::setMeasurement(orientation,yawStamp);
        attitude::stabilize(0,0,yawStick,0,0,orientation.euler().z,0,0,measuredRate,
                            tick,r,p,y,commandedRate);
    };
    attitude::reset();
    float heading = 3.1f;
    const float pilotTurnRate = g_params.pilot_yaw_rate*.01745329252f * .5f;
    for (int i=0;i<200;++i) yawTick(heading,pilotTurnRate,NAN,.5f);
    // A release that crosses ±pi should brake at the shaped rate and capture
    // where the hull settles, including the motion after the stick was released.
    for (unsigned i=1;i<=150;++i) {
        const float rate = std::fmax(0.f,pilotTurnRate-i*.006f);
        heading += rate*tick;
        yawTick(heading,rate,NAN);
        assert(std::fabs(y) < 1e-4f);
    }
    for (int i=0;i<65;++i) yawTick(heading,0,NAN);
    assert(std::fabs(y) < 1e-6f);
    yawTick(heading+.12f,0,NAN);
    assert(y < 0);
    // An explicit mission heading takes ownership during braking.
    yawTick(heading,0,0);
    attitude::holdYaw(heading+.2f);
    for (int i=0;i<5;++i) yawTick(heading,0,NAN);
    assert(y > .02f);

    attitude::reset();
    const auto banked = Quaternion::fromEuler(.6f,0,.4f);
    for (int i=0;i<150;++i) {
        yawStamp += 2000;
        attitude::setMeasurement(banked,yawStamp);
        attitude::stabilize(1,0,0,.6f,0,.4f,0,0,0,tick,r,p,y,.55f);
    }
    assert((Vector{r,p,y}-banked.inverse().rotate({0,0,.55f})).norm() < 1e-4f);

    // Lower yaw acceleration independently. A yaw-only command at nonzero
    // roll must remain about local down from the first acceleration step.
    g_params.atc_acc_yaw = 20;
    attitude::reset();
    yawStamp += 2000;
    attitude::setMeasurement(banked,yawStamp);
    attitude::stabilize(1,0,0,.6f,0,.4f,0,0,0,tick,r,p,y,.55f);
    const Vector downInBody = banked.inverse().rotate({0,0,1});
    constexpr float slowYawAccel = 20*.01745329252f;
    assert((Vector{r,p,y}-downInBody*(slowYawAccel*tick/downInBody.z)).norm() < 1e-6f);
    attitude::reset();
    attitude::acro(1,0,0,0,0,0,tick,r,p,y);
    assert(std::fabs(r-.006f) < 1e-6f);
    attitude::reset();
    attitude::acro(0,0,1,0,0,0,tick,r,p,y);
    assert(std::fabs(y-slowYawAccel*tick) < 1e-6f);

    // A slow yaw axis still brakes past the old 1.25 s release deadline.
    attitude::reset();
    heading = 0;
    constexpr float turnRate = .65f;
    for (int i=0;i<1050;++i) yawTick(heading,0,turnRate);
    for (int i=1;i<=750;++i) {
        const float rate = turnRate-i*slowYawAccel*tick;
        heading += rate*tick;
        yawTick(heading,rate,NAN);
        assert(rate > .10f && std::fabs(y) < 1e-4f);
    }
    g_params.atc_acc_yaw = DEF_ATC_ACC_MAX;

    // An armed control-mode handoff keeps the shaped rates and accumulated I.
    // A hard reset still clears both for disarm and fault handling.
    attitude::reset();
    g_params.rat_rll_p = .25f;
    g_params.rat_rll_i = .05f;
    g_params.rat_rll_imax = .5f;
    for (int i=0;i<450;++i) {
        yawStamp += 2000;
        attitude::setMeasurement({},yawStamp);
        attitude::acro(.4f,0,0,0,0,0,tick,r,p,y);
    }
    const float rollBefore = r, integralBefore = attitude::rateIntegralOutput(0);
    assert(rollBefore > .35f && integralBefore > .04f);
    attitude::handoff();
    assert(attitude::rateIntegralOutput(0) == integralBefore);
    yawTick(0,0,NAN);
    assert(std::fabs(r-rollBefore) < .005f);
    attitude::reset();
    yawTick(0,0,NAN);
    assert(r == 0 && attitude::rateIntegralOutput(0) == 0);
    // A held heading outlives a change of mode; a steered one, or one an ACRO spell left behind, does not.
    attitude::reset();
    for (int i=0;i<200;++i) yawTick(.2f,0,NAN);
    assert(std::fabs(attitude::heldHeading()-.2f) < 1e-5f);
    attitude::handoff();
    yawTick(.3f,0,NAN);
    assert(std::fabs(attitude::heldHeading()-.2f) < 1e-5f && y < 0);
    yawTick(.3f,.2f,.2f);
    assert(std::isnan(attitude::heldHeading()));
    attitude::handoff();
    for (int i=0;i<200;++i) yawTick(.3f,0,NAN);
    assert(std::fabs(attitude::heldHeading()-.3f) < 1e-5f);
    for (int i=0;i<50;++i) {
        yawStamp += 2000;
        attitude::setMeasurement({},yawStamp);
        attitude::acro(0,0,0,0,0,0,tick,r,p,y);
    }
    assert(std::isnan(attitude::heldHeading()));
    attitude::handoff();
    for (int i=0;i<200;++i) yawTick(.6f,0,NAN);
    assert(std::fabs(attitude::heldHeading()-.6f) < 1e-5f);
    attitude::reset();
    assert(std::isnan(attitude::heldHeading()));
    yawTick(0,0,NAN);
    // Target feedforward shares FLTT with feedback and keeps its steady gain.
    g_params = Params{};
    g_params.rat_rll_ff = .5f;
    g_params.rat_rll_fltt = 5.f;
    attitude::reset();
    attitude::acro(0,0,0,0,0,0,tick,r,p,y);
    assert(r == 0);
    attitude::acro(.5f,0,0,0,0,0,tick,r,p,y);
    assert(attitude::trackingTarget(loggedTarget));
    const float alpha = tick / (tick + 1.f / (2.f * float(M_PI) * 5.f));
    assert(std::fabs(r - .5f * alpha * loggedTarget.x) < 1e-6f);
    for (unsigned i = 0; i < 1200; ++i)
        attitude::acro(.5f,0,0,0,0,0,tick,r,p,y);
    assert(attitude::trackingTarget(loggedTarget));
    assert(std::fabs(r - .5f * loggedTarget.x) < 1e-5f);

    // On reversal, saturation of the previous positive effort should not
    // freeze a negative correction. A negative integral can unwind to zero
    // against a positive clip and stops there until authority returns.
    for (const float sign : {-1.f, 1.f}) {
        PID directional;
        directional.setGains(0, 1, 0);
        directional.setFilters(0, 0);
        directional.setDirectionalAuthority(.25f, sign*.4f);
        for (unsigned i=0; i<20; ++i)
            directional.update(sign, 0, tick);
        assert(directional.integralOutput() == 0);
        directional.update(-sign, 0, tick, -sign*.2f);
        assert(directional.integralOutput()*sign < 0);
        directional.update(sign*2, 0, tick);
        assert(directional.integralOutput() == 0);
        directional.setDirectionalAuthority(1, sign*.4f);
        directional.update(sign, 0, tick);
        assert(directional.integralOutput()*sign > 0);
        directional.setDirectionalAuthority(0, sign*.4f);
        directional.update(-sign*2, 0, tick);
        assert(directional.integralOutput() == 0);
        directional.update(-sign*2, 0, tick);
        directional.update(sign*2, 0, tick);
        assert(directional.integralOutput() == 0);
        directional.reset();
        directional.update(sign, 0, tick);
        assert(directional.integralOutput()*sign > 0);
    }
    // Exercise the normal ACRO entry with independent allocation directions.
    g_params = Params{};
    g_params.rat_rll_i = g_params.rat_pit_i = g_params.rat_yaw_i = 1;
    g_params.rat_rll_imax = g_params.rat_pit_imax = g_params.rat_yaw_imax = 1;
    attitude::reset();
    attitude::setAuthority(.5f, .5f, 1.f, {1,-1,0});
    attitude::acro(.5f,.5f,.5f,0,0,0,tick,r,p,y);
    assert(attitude::rateIntegralOutput(0) == 0);
    assert(attitude::rateIntegralOutput(1) > 0 && attitude::rateIntegralOutput(2) > 0);
    g_params.rat_rll_p = .7f;
    g_params.rat_rll_pdmx = .08f;
    attitude::setMeasurement({}, yawStamp+5000);
    assert(std::isnan(attitude::rateFeedbackScale().x));
    assert(std::fabs(attitude::rateAxis(0,0,.8f,tick) + .08f) < .005f);
    assert(attitude::rateFeedbackScale().x < .2f && std::isnan(attitude::rateFeedbackScale().y));

    puts("ICM attitude: holdover, rate shaping, timestamped notch, feedback limits and directional anti-windup PASS");
}
