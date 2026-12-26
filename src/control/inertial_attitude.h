#pragma once

#include <stdint.h>
#include "config.h"
#include "control/rotation.h"
#include "control/reference_check.h"

namespace inertial {
using rotation::Quaternion;
using rotation::Vector;

enum class ArmState { Unknown, Disarmed, Armed };

class Attitude {
public:
    static constexpr float gravity = 9.80665f;
    static constexpr uint32_t gyroMaxAgeUs = ICM_GYRO_FRESHNESS_US;
    static constexpr uint32_t tiltMaxAgeUs = 3000000;

    bool advance(uint32_t stamp, Vector gyro, Vector accel, uint32_t refStamp,
                 Quaternion ref, ArmState armState, bool propulsionQuiet,
                 ReferenceCheck* check = nullptr) {
        if (check) *check = {};
        if (!stamp || stamp == previous_) return false;
        const uint32_t gap = stamp-previous_;
        const bool continuous = previous_ && gap <= gyroMaxAgeUs;
        previous_ = stamp;
        const float rate = gyro.norm(), force = accel.norm();
        // Rotation preserves magnitude, so a clipped chip axis exceeds these bounds
        // even when the body-frame components distribute it across multiple axes.
        if (!std::isfinite(rate) || !std::isfinite(force) || rate >= 17.3f || force >= 77) {
            invalidate();
            return false;
        }
        if (!continuous || (initialized_ && stamp-lastBnoTilt_ >= holdoverMaxUs)) invalidate();

        // The BNO task can publish a quaternion after the ICM data-ready
        // edge and before the worker completes its read. Use the preceding
        // reference for that sample and keep the new one for the next edge.
        if (!refStamp) {
            latestReference_ = previousReference_ = {};
        } else if (!latestReference_.stamp ||
                   static_cast<int32_t>(refStamp-latestReference_.stamp) > 0) {
            previousReference_ = latestReference_;
            latestReference_.stamp = refStamp;
            latestReference_.attitude = ref;
        }
        const auto& aligned = static_cast<int32_t>(stamp-latestReference_.stamp) < 0
                                  ? previousReference_ : latestReference_;
        refStamp = aligned.stamp;
        ref = aligned.attitude;
        const bool refRecent = refStamp && static_cast<int32_t>(stamp-refStamp) >= 0 &&
                               stamp-refStamp <= 35000;
        const bool gravityLike = std::fabs(force-gravity) < .08f*gravity;
        const Vector down{0,0,1};
        const Vector referenceDown = ref.inverse().rotate(down);
        const bool agreesWithRef = refRecent && gravityLike &&
            referenceDown.dot(accel*(-1/force)) > .990f;
        Vector moving;
        if (!initialized_ && moving_.add(stamp, gyro, armState, latestReference_.stamp == refStamp,
                                         agreesWithRef, refStamp, ref, moving)) {
            // In the hands or in moving water there is no still second to wait for.
            start(stamp, moving, ref);
        } else if (!initialized_) {
            // The gyro bias is measured by the ICM during continuous
            // stillness. Check the BNO frame whenever a fresh report exists,
            // and require a fresh agreement both to start and to seed tilt.
            if (armState == ArmState::Armed || !gravityLike || !latestReference_.stamp ||
                rate > seedPeakRate || (refRecent && !agreesWithRef)) {
                resetBiasSeed();
                return false;
            }
            // A ready interrupt can preempt the owner of the control mutex.
            // Briefly pause accumulation on a missed snapshot. Neither a bias
            // sample nor a completed seed can use an unverified arm state.
            if (armState == ArmState::Unknown) {
                if (!lastDisarmed_ || stamp-lastDisarmed_ >= gyroMaxAgeUs) resetBiasSeed();
                return false;
            }
            lastDisarmed_ = stamp;
            if (agreesWithRef) lastSeedAgreement_ = stamp;
            if (!lastSeedAgreement_ || stamp-lastSeedAgreement_ >= seedMaxReferenceSilenceUs) {
                resetBiasSeed();
                return false;
            }
            if (!count_ && agreesWithRef) seedReference_ = ref;
            // Check body rotation on the independent reference. Quaternion
            // sign flips are equivalent, so compare the absolute dot product.
            if (agreesWithRef &&
                std::fabs(seedReference_.w*ref.w + seedReference_.v.dot(ref.v)) < seedReferenceDot) {
                resetBiasSeed();
                return false;
            }
            // One second of stillness, whatever the ICM's output rate: the span is
            // measured on the sample stamps, so a 200 Hz seed completes on its 200th
            // sample as it always did and a 500 Hz one averages about 500.
            if (!count_ || lastSeed_-seedStart_ < seedSpanUs) {
                if (!count_) seedStart_ = stamp;
                lastSeed_ = stamp;
                biasSum_ = biasSum_ + gyro;
                biasSumSq_ += gyro.dot(gyro);
                ++count_;
            }
            if (count_ < seedMinSamples || lastSeed_-seedStart_ < seedSpanUs || !agreesWithRef)
                return false;
            const Vector mean = biasSum_*(1.f/count_);
            const float meanSq = mean.dot(mean);
            const float variance = biasSumSq_/count_ - meanSq;
            if (meanSq > seedMeanLimit*seedMeanLimit || variance > seedRmsLimit*seedRmsLimit) {
                resetBiasSeed();
                return false;
            }
            start(stamp, mean, ref);
        } else {
            const float halfDt = gap*.5e-6f;
            const Vector delta = (rate_+gyro-bias_)*halfDt;
            attitude_ = (attitude_*Quaternion::fromVector(delta)).normalized();
            // What the tracked bias turned it: that follows the BNO as well.
            const Vector turned = attitude_.rotate(biasChange()*(-2*halfDt));
            pulled_ = pulled_ + Vector{turned.x, turned.y, 0};
        }
        history_[next_].stamp = stamp;
        history_[next_].attitude = attitude_;
        next_ = (next_+1)%historySize;
        if (used_ < historySize) ++used_;

        // Classify each distinct, time-aligned reference once. A repeated
        // sample must not become a new rejection as its timestamp ages.
        if (check && refStamp && int32_t(stamp-refStamp) >= 0 && refStamp != observed_) {
            observed_ = refStamp;
            check->ageUs = stamp-refStamp;
            check->result = refRecent ? ReferenceCheck::History : ReferenceCheck::Old;
        }
        if (refRecent && refStamp != lastReference_) {
            // Compare in a common time slice, then apply a bounded correction in world tilt.
            lastReference_ = refStamp;
            for (unsigned i = 0; i < used_; ++i) {
                const Point& point = history_[(next_+historySize-1-i)%historySize];
                if (static_cast<int32_t>(refStamp-point.stamp) < 0) continue;
                // Rotation around gravity leaves the tilt reference usable during a yaw turn.
                if (refStamp-point.stamp > 10000) break;
                if (!agreesWithRef) {
                    if (check) check->result = ReferenceCheck::Gravity;
                    break;
                }
                if ((gyro-bias_).cross(referenceDown).norm() > .45f) {
                    if (check) check->result = ReferenceCheck::Rate;
                    break;
                }
                if (check) check->result = ReferenceCheck::Error;
                const Vector error = point.attitude.rotate(rotation::tiltError(point.attitude, ref));
                if (error.norm() < .26f) {
                    if (check) check->result = ReferenceCheck::Accepted;
                    const float elapsed = (stamp-lastBnoTilt_)*1e-6f;
                    const float gain = restoreGain*(elapsed < .020f ? elapsed : .020f);
                    attitude_ = (Quaternion::fromVector({error.x*gain,error.y*gain,0}) *
                                 attitude_).normalized();
                    pulled_ = pulled_ + Vector{error.x*gain, error.y*gain, 0};
                    trackBias(error, ref, point.attitude, stamp-lastBnoTilt_);
                    lastBnoTilt_ = stamp;
                    quietSince_ = 0;
                    gravityCorrectionUsed_ = 0;
                }
                break;
            }
        }
        rate_ = gyro-bias_;
        updateGravityHoldover(stamp, gap, accel, force, propulsionQuiet);
        // Accelerometer specific force points up at rest in a forward-right-down frame.
        linear_ = accel + attitude_.inverse().rotate(down*gravity);
        if (!tiltUsable(stamp)) {
            // Recovery seeds a new estimate only while disarmed.
            invalidate();
            return false;
        }
        return true;
    }

    bool fresh(uint32_t now) const {
        return initialized_ && now-previous_ < gyroMaxAgeUs && tiltUsable(now);
    }
    bool referenceFresh(uint32_t now) const {
        return initialized_ && now-lastBnoTilt_ < referenceMaxAgeUs;
    }
    // Motion pauses the tilt check by design: turning or shaking fails the rate and
    // gravity gates for under a second while the gyro carries attitude. Tell the
    // operator only when the pause is long, still well before tiltMaxAgeUs.
    bool referenceOverdue(uint32_t now) const {
        return initialized_ && now-lastBnoTilt_ >= referenceNoticeUs;
    }
    uint32_t generation() const { return generation_; }
    uint32_t stamp() const { return previous_; }
    Quaternion attitude() const { return attitude_; }
    Vector rate() const { return rate_; }
    Vector linear() const { return linear_; }
    // How far the references have tilted the attitude since it began, themselves and by the bias that follows them, rad about north and east:
    // the attitude without that is the gyro's own, with the bias it began with.
    // The BNO's level wanders by a third of a degree in seconds, and the restore follows it; the gyro's own is off by about as much,
    // but stays there. An error that stays is one the bottom camera shows (velocity_estimator.h, bias), and 0.3 degrees are 0.05 m/s2.
    Vector pulled() const { return pulled_; }

    // Bias tracking: the seed is measured once, disarmed and still, and a warming hull moves
    // a MEMS gyro's bias while the vehicle runs. With tau > 0 the bias follows the BNO
    // reference in every axis, in the frame the tilt check has already matched: roll and
    // pitch from the tilt error (the integral half of a Mahony filter beside the existing
    // restore), heading from the reference's heading, proportional and integral. tau is
    // the bias time constant in seconds; 0 holds the seed and the gyro's heading as before.
    // The change from the seed is bounded.
    void setBiasTau(float seconds) { biasTau_ = seconds > 0 && seconds < 3600 ? seconds : 0; }
    Vector bias() const { return bias_; }
    Vector biasChange() const { return bias_-seedBias_; }

    // North has moved by this much (the heading reference locked). The attitude and its bias
    // stand; only the frame turns, and the new generation tells the controllers so. Dropping
    // the estimate instead cost a hull in the water its attitude until it next lay still.
    void turnHeading(float by) {
        if (!initialized_) return invalidate();
        const Quaternion turn = Quaternion::fromVector({0,0,by});
        attitude_ = (turn*attitude_).normalized();
        for (Point& point : history_) point.attitude = (turn*point.attitude).normalized();
        latestReference_ = previousReference_ = {};   // these were read against the old north
        const float c = std::cos(by), s = std::sin(by);
        pulled_ = {c*pulled_.x-s*pulled_.y, s*pulled_.x+c*pulled_.y, 0};
        ++generation_;
    }

    void invalidate() {
        if (initialized_) ++generation_;
        initialized_ = false;
        resetBiasSeed();
        moving_ = {};
        next_ = used_ = 0;
        lastReference_ = observed_ = 0;
        latestReference_ = previousReference_ = {};
        quietSince_ = 0;
        gravityHoldover_ = false;
        gravityCorrectionUsed_ = 0;
    }

private:
    // Just under 1 s: 199 periods at 200 Hz is 0.995 s, 198 is 0.990.
    static constexpr uint32_t seedSpanUs = 992500;
    static constexpr unsigned seedMinSamples = 100;   // a gap-ridden second is no seed
    static constexpr uint32_t seedMaxReferenceSilenceUs = 100000;
    static constexpr float seedPeakRate = .10f;    // reject abrupt motion immediately
    static constexpr float seedMeanLimit = .045f;  // rad/s, maximum bias
    static constexpr float restoreGain = .5f;      // 1/s, the tilt restore below
    static constexpr float biasChangeLimit = .02f; // rad/s a tracked bias may move from its seed
    static constexpr float seedRmsLimit = .045f;   // rad/s, max gyro residual RMS
    static constexpr float seedReferenceDot = .99995f; // about 1.15 degrees
    static constexpr uint32_t referenceMaxAgeUs = 500000;
    static constexpr uint32_t referenceNoticeUs = 1500000;
    static constexpr uint32_t quietTimeUs = 500000;
    static constexpr uint32_t holdoverMaxUs = 8000000;
    static constexpr float gravityCorrectionLimit = .02618f; // 1.5 degrees per outage

    // The gyro's bias on a hull that will not lie still. Over a window the gyro is integrated
    // from the BNO's attitude; what the BNO then says it turned less is the bias. Two windows
    // in a row must agree, so neither a wandering gyro nor a wrong reference passes. The
    // reference's own bias is as unknown to this as to the still seed.
    class MovingSeed {
    public:
        // True once, with the bias, when ref is where the attitude starts.
        bool add(uint32_t stamp, Vector gyro, ArmState armState, bool newest, bool agrees,
                 uint32_t refStamp, Quaternion ref, Vector& bias) {
            const uint32_t gap = stamp-previous_;
            previous_ = stamp;
            const Vector middle = (gyro+last_)*.5f;
            last_ = gyro;
            if (armState != ArmState::Disarmed || gyro.norm() > peakRate) {
                begun_ = have_ = false;
                return false;
            }
            if (begun_) turned_ = (turned_*Quaternion::fromVector(middle*(gap*1e-6f))).normalized();
            // An end is a sample whose own reference is fresh and has gravity on its side.
            if (!newest || !agrees || refStamp == lastRef_) return false;
            lastRef_ = refStamp;
            if (begun_ && stamp-start_ < spanUs) return false;
            const bool ended = begun_ && stamp-start_ < 2*spanUs;
            const Vector left = (ref.inverse()*turned_).shortestVector()*(1e6f/(stamp-start_));
            const bool sound = ended && left.norm() <= seedMeanLimit;
            const bool agreed = sound && have_ && (left-first_).norm() <= agreement;
            bias = (left+first_)*.5f;
            have_ = sound;
            first_ = left;
            begun_ = true;
            start_ = stamp;
            turned_ = ref;
            return agreed;
        }
    private:
        static constexpr uint32_t spanUs = 2500000;
        static constexpr float peakRate = .6f;     // rad/s: held in water stays under half of it
        static constexpr float agreement = .006f;  // rad/s between two windows: twice the BNO's noise over one
        Quaternion turned_;
        Vector last_, first_;
        uint32_t start_ = 0, previous_ = 0, lastRef_ = 0;
        bool begun_ = false, have_ = false;
    };

    void start(uint32_t stamp, Vector bias, Quaternion ref) {
        bias_ = seedBias_ = bias;
        attitude_ = ref;
        pulled_ = {};
        initialized_ = true;
        lastBnoTilt_ = stamp;
    }

    void trackBias(Vector worldError, Quaternion ref, Quaternion estimate, uint32_t sinceLastUs) {
        if (biasTau_ <= 0) return;
        // Roll and pitch: the restore turns the estimate by gain*error; a bias leaves a
        // standing error, and its integral moves the bias the other way.
        const float dt = (sinceLastUs < 50000 ? sinceLastUs : 50000)*1e-6f;
        const float ki = restoreGain/biasTau_;
        const Vector bodyTilt = attitude_.inverse().rotate({worldError.x, worldError.y, 0});
        Vector next = bias_-bodyTilt*(ki*dt);
        // Heading: the reference's against this estimate's at the same instant (the
        // time-aligned history point, so the BNO's latency cancels). A proportional pull about
        // world down and an integral into the bias, critically damped with T = tau/2: a
        // drifting bias leaves a heading error of its ramp rate times T squared, and the
        // offset from the seed's own error is pulled out. The reference's heading drifts far
        // slower than a seed frozen in a warming gyro (the truth case in icm_control).
        const float difference = wrap(ref.euler().z-estimate.euler().z);
        const float period = biasTau_*.5f;
        attitude_ = (Quaternion::fromVector({0, 0, difference*(2*dt/period)})*attitude_).normalized();
        next = next-attitude_.inverse().rotate({0, 0, difference})*(dt/(period*period));
        const Vector change = next-seedBias_;
        bias_ = seedBias_+Vector{clampBias(change.x), clampBias(change.y), clampBias(change.z)};
    }
    static float wrap(float a) {
        while (a > 3.14159265f) a -= 6.2831853f;
        while (a < -3.14159265f) a += 6.2831853f;
        return a;
    }
    static float clampBias(float v) { return v > biasChangeLimit ? biasChangeLimit : v < -biasChangeLimit ? -biasChangeLimit : v; }

    void resetBiasSeed() {
        biasSum_ = {};
        biasSumSq_ = 0;
        count_ = 0;
        seedStart_ = lastSeed_ = 0;
        lastSeedAgreement_ = lastDisarmed_ = 0;
    }

    bool tiltUsable(uint32_t now) const {
        const uint32_t age = now-lastBnoTilt_;
        return age < tiltMaxAgeUs || (gravityHoldover_ && age < holdoverMaxUs);
    }

    void updateGravityHoldover(uint32_t stamp, uint32_t gap, Vector accel, float force,
                               bool propulsionQuiet) {
        gravityHoldover_ = false;
        if (referenceFresh(stamp) || !propulsionQuiet || rate_.norm() > .20f ||
            std::fabs(force-gravity) > .03f*gravity) {
            quietSince_ = 0;
            return;
        }
        const Vector down{0,0,1};
        const Vector measuredDown = attitude_.rotate(accel*(-1/force));
        // Near-level specific force alone cannot rule out steady translation. Bound
        // disagreement with the gyro prediction and the total correction in this outage.
        if (measuredDown.z < .99756f) { // 4 degrees
            quietSince_ = 0;
            return;
        }
        const bool steady = quietSince_ && previousDown_.dot(measuredDown) > .99966f;
        previousDown_ = measuredDown;
        if (!steady) quietSince_ = stamp;
        if (stamp-quietSince_ < quietTimeUs) return;
        gravityHoldover_ = true;

        const Vector error = measuredDown.cross(down); // world tilt only
        const float errorMagnitude = error.norm();
        if (errorMagnitude <= 1e-6f || gravityCorrectionUsed_ >= gravityCorrectionLimit) return;
        const float correction = std::fmin(errorMagnitude*.45f*gap*1e-6f,
                                          gravityCorrectionLimit-gravityCorrectionUsed_);
        attitude_ = (Quaternion::fromVector(error*(correction/errorMagnitude)) *
                     attitude_).normalized();
        pulled_ = pulled_ + error*(correction/errorMagnitude);
        gravityCorrectionUsed_ += correction;
    }

    struct Point { uint32_t stamp = 0; Quaternion attitude; };
    static constexpr unsigned historySize = 12;
    Point history_[historySize];
    Point latestReference_, previousReference_;
    unsigned next_ = 0, used_ = 0, count_ = 0;
    uint32_t observed_ = 0;
    uint32_t previous_ = 0, lastBnoTilt_ = 0, lastReference_ = 0, generation_ = 1;
    uint32_t quietSince_ = 0, lastSeedAgreement_ = 0, lastDisarmed_ = 0;
    uint32_t seedStart_ = 0, lastSeed_ = 0;
    bool initialized_ = false, gravityHoldover_ = false;
    float gravityCorrectionUsed_ = 0;
    MovingSeed moving_;
    Quaternion attitude_, seedReference_;
    float biasSumSq_ = 0;
    Vector biasSum_, bias_, seedBias_, rate_, linear_, previousDown_, pulled_;
    float biasTau_ = 0;
};
} // namespace inertial
