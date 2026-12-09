#pragma once

#include <stdint.h>
#include "control/rotation.h"

namespace inertial {
using rotation::Quaternion;
using rotation::Vector;

class Attitude {
public:
    static constexpr float gravity = 9.80665f;
    static constexpr uint32_t gyroMaxAgeUs = 20000;
    static constexpr uint32_t tiltMaxAgeUs = 3000000;

    bool advance(uint32_t stamp, Vector gyro, Vector accel, uint32_t refStamp,
                 Quaternion ref, bool disarmed) {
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
        if (!continuous) invalidate();

        const bool refRecent = refStamp && static_cast<int32_t>(stamp-refStamp) >= 0 &&
                               stamp-refStamp <= 35000;
        const bool gravityLike = std::fabs(force-gravity) < .08f*gravity;
        const Vector down{0,0,1};
        const Vector referenceDown = ref.inverse().rotate(down);
        const bool agreesWithRef = refRecent && gravityLike &&
            referenceDown.dot(accel*(-1/force)) > .990f;
        if (!initialized_) {
            if (!disarmed || !agreesWithRef || rate > .045f) {
                biasSum_ = {};
                count_ = 0;
                return false;
            }
            biasSum_ = biasSum_ + gyro;
            if (++count_ < 200) return false;
            bias_ = biasSum_*(1.f/count_);
            attitude_ = ref;
            initialized_ = true;
            lastTilt_ = stamp;
        } else {
            const float halfDt = gap*.5e-6f;
            const Vector delta = (rate_+gyro-bias_)*halfDt;
            attitude_ = (attitude_*Quaternion::fromVector(delta)).normalized();
        }
        history_[next_].stamp = stamp;
        history_[next_].attitude = attitude_;
        next_ = (next_+1)%historySize;
        if (used_ < historySize) ++used_;

        if (refRecent && refStamp != lastReference_) {
            // Compare in a common time slice, then apply a bounded correction in world tilt.
            lastReference_ = refStamp;
            for (unsigned i = 0; i < used_; ++i) {
                const Point& point = history_[(next_+historySize-1-i)%historySize];
                if (static_cast<int32_t>(refStamp-point.stamp) < 0) continue;
                // Rotation around gravity leaves the tilt reference usable during a yaw turn.
                if (refStamp-point.stamp > 10000 || !agreesWithRef ||
                    (gyro-bias_).cross(referenceDown).norm() > .45f) break;
                const Vector error = point.attitude.rotate(rotation::tiltError(point.attitude, ref));
                if (error.norm() < .26f) {
                    const float elapsed = (stamp-lastTilt_)*1e-6f;
                    const float gain = .5f*(elapsed < .020f ? elapsed : .020f);
                    attitude_ = (Quaternion::fromVector({error.x*gain,error.y*gain,0}) *
                                 attitude_).normalized();
                    lastTilt_ = stamp;
                }
                break;
            }
        }
        rate_ = gyro-bias_;
        // Accelerometer specific force points up at rest in a forward-right-down frame.
        linear_ = accel + attitude_.inverse().rotate(down*gravity);
        if (stamp-lastTilt_ >= tiltMaxAgeUs) {
            // Recovery seeds a new estimate only while disarmed.
            invalidate();
            return false;
        }
        return true;
    }

    bool fresh(uint32_t now) const {
        return initialized_ && now-previous_ < gyroMaxAgeUs && now-lastTilt_ < tiltMaxAgeUs;
    }
    uint32_t generation() const { return generation_; }
    uint32_t stamp() const { return previous_; }
    Quaternion attitude() const { return attitude_; }
    Vector rate() const { return rate_; }
    Vector linear() const { return linear_; }

    void invalidate() {
        if (initialized_) ++generation_;
        initialized_ = false;
        biasSum_ = {};
        count_ = 0;
        next_ = used_ = 0;
        lastReference_ = 0;
    }

private:
    struct Point { uint32_t stamp = 0; Quaternion attitude; };
    static constexpr unsigned historySize = 12;
    Point history_[historySize];
    unsigned next_ = 0, used_ = 0, count_ = 0;
    uint32_t previous_ = 0, lastTilt_ = 0, lastReference_ = 0, generation_ = 1;
    bool initialized_ = false;
    Quaternion attitude_;
    Vector biasSum_, bias_, rate_, linear_;
};
} // namespace inertial
