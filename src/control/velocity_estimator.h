#pragma once
// =============================================================================
//  control/velocity_estimator — body velocity between camera samples.
//
//  The downward camera measures the hull's velocity over the floor about ten
//  times a second, 50 to 150 ms late. A distance leg that integrates only those
//  samples is blind between them and ends on the first short gap (#124). This
//  carries the velocity through: it predicts every control tick, from the
//  accelerometer when there is one and from a thrust model when there is not,
//  and corrects with each camera sample at the instant that sample describes.
//
//  Per body axis the state is [displacement, velocity, accelerometer bias] with
//  its 3x3 covariance. Displacement is in the state, and not left for the leg to
//  integrate, for two reasons. A camera sample then also corrects the distance
//  already covered on the velocity error it reveals, which a filter that only
//  minimises the velocity error at each instant does not do (its errors are
//  small but slow, and it is their integral a leg lives on). And the variance
//  of the displacement is then a number the filter owns, so "is this distance
//  still known" is read, not guessed.
//
//  The two axes share nothing but the yaw-rate term that rotates a body-frame
//  velocity with the hull; their cross covariance is not carried. Displacement
//  is summed along the body axes, which is the distance travelled for a leg that
//  holds its heading, as every measured leg does.
//
//  FRAME. x forward, y starboard, yaw rate positive clockwise seen from above,
//  the same as VISION_SPEED_ESTIMATE and ATTITUDE. Then
//      vx' = ax + r*vy        vy' = ay - r*vx
//  for an acceleration with gravity removed, and the same two terms appear in
//  the thrust model, because both describe a velocity resolved in a turning frame.
//
//  Pure: <cmath> and <cstdint> only, no clock, no globals. Time is the caller's
//  board-clock microseconds, so test/native/ runs the lines the board runs.
// =============================================================================
#include <cmath>
#include <cstdint>
#include <initializer_list>

namespace velocity_estimator {

struct Config {
    // Thrust model, per axis: v' = accel * demand - drag * v * |v|.
    //   accel: the acceleration a full demand gives from rest, m/s^2. It is the
    //          axis's thrust over its mass with added mass, so it can be computed
    //          from the frame's authority and one thruster's measured force, or
    //          read off the first instants of a recorded step.
    //   drag:  1/m. The terminal speed at full demand is sqrt(accel / drag), which
    //          is how a recorded step gives it.
    // Quadratic drag, not a time constant: a hull's time constant changes with its
    // speed, and a leg spends its whole life changing speed. Zero means unknown,
    // and an unknown model predicts nothing and says so (modelKnown()).
    float accel_x = 0.0f, drag_x = 0.0f;
    float accel_y = 0.0f, drag_y = 0.0f;
    // What the predictions are worth, as a rate of variance growth.
    float accel_noise    = 0.02f;    // m/s^2 per sqrt(Hz): white accelerometer noise
    float bias_walk      = 0.005f;   // m/s^2 per sqrt(s): how fast the bias wanders
    float model_noise    = 0.10f;    // m/s per sqrt(s): the thrust model's own error
    float bias_sigma0    = 0.30f;    // m/s^2: how wrong the bias may be at start
    float velocity_sigma0 = 0.50f;   // m/s: how wrong the velocity may be at start
    float sample_var_floor = 1e-4f;  // (m/s)^2: no camera sample is better than 1 cm/s
    float max_speed      = 3.0f;     // m/s: a state beyond this is a fault, not a speed
};

struct Axis {
    float p = 0.0f, v = 0.0f, bias = 0.0f;
    // Covariance, upper triangle: displacement, velocity, bias.
    float ppp = 0.0f, ppv = 0.0f, ppb = 0.0f, pvv = 0.0f, pvb = 0.0f, pbb = 0.0f;
};

class Estimator {
public:
    // Past velocity is kept every HISTORY_STEP_US for HISTORY_LEN steps, so a
    // sample up to about 0.6 s old can be compared with what was believed then.
    static constexpr int      HISTORY_LEN     = 64;
    static constexpr uint32_t HISTORY_STEP_US = 10000;

    enum Source : uint8_t { SOURCE_NONE = 0, SOURCE_MODEL = 1, SOURCE_ACCEL = 2 };

    void configure(const Config& c) { cfg_ = c; }
    const Config& config() const { return cfg_; }

    // The thrust model is usable only when both of its numbers were given.
    bool modelKnown(bool sway) const {
        return sway ? (cfg_.accel_y > 0.0f && cfg_.drag_y > 0.0f)
                    : (cfg_.accel_x > 0.0f && cfg_.drag_x > 0.0f);
    }

    void reset(uint64_t now_us, float vx = 0.0f, float vy = 0.0f) {
        x_ = Axis{}; y_ = Axis{};
        x_.v = vx; y_.v = vy;
        x_.pvv = y_.pvv = cfg_.velocity_sigma0 * cfg_.velocity_sigma0;
        x_.pbb = y_.pbb = cfg_.bias_sigma0 * cfg_.bias_sigma0;
        head_ = 0; count_ = 0;
        last_us_ = now_us; last_sample_us_ = 0; last_capture_us_ = 0;
        carried_us_ = 0; drifted_ = 0.0f;
        source_ = SOURCE_NONE;
        push(now_us);
    }

    // One control tick. `ax`, `ay`: body acceleration with gravity removed, used
    // only when `accel_ok`. `demand_x`, `demand_y`: the surge and sway demands
    // actually sent to the mixer, -1..1, used when there is no accelerometer.
    // `yaw_rate` in rad/s.
    void predict(uint64_t now_us, bool accel_ok, float ax, float ay,
                 float demand_x, float demand_y, float yaw_rate) {
        if (now_us <= last_us_) return;
        float dt = (now_us - last_us_) * 1e-6f;
        last_us_ = now_us;
        if (dt > 0.1f) dt = 0.1f;                 // a stalled loop is not 0.1 s of physics
        if (!std::isfinite(yaw_rate)) yaw_rate = 0.0f;
        accel_ok = accel_ok && std::isfinite(ax) && std::isfinite(ay);

        const float vx0 = x_.v, vy0 = y_.v;
        if (accel_ok) {
            stepAccel(x_, ax, dt);
            stepAccel(y_, ay, dt);
            source_ = SOURCE_ACCEL;
        } else {
            const bool mx = modelKnown(false), my = modelKnown(true);
            stepModel(x_, mx, cfg_.accel_x, cfg_.drag_x, demand_x, dt);
            stepModel(y_, my, cfg_.accel_y, cfg_.drag_y, demand_y, dt);
            source_ = (mx || my) ? SOURCE_MODEL : SOURCE_NONE;
        }
        // The body frame turned under the velocity.
        x_.v += yaw_rate * vy0 * dt;
        y_.v -= yaw_rate * vx0 * dt;
        guard(x_); guard(y_);

        if (now_us - history_us_[newest()] >= HISTORY_STEP_US) push(now_us);
    }

    // The speed as another filter has it, for a tick the camera is silent in: held as it is, with its doubt, so the place goes on by it. That
    // filter's error is the same from tick to tick, so it is no measurement to be meaned with others.
    void carry(float vx, float vy, float sigma) {
        if (!std::isfinite(vx) || !std::isfinite(vy) || !(sigma > 0.0f)) return;
        x_.v = vx; y_.v = vy;
        x_.pvv = y_.pvv = sigma * sigma;
        x_.pvb = y_.pvb = 0.0f;
        // How wrong the place is and how wrong this speed is hang together by the way swum on it and by nothing older: it is one error that grows, not a new
        // one each tick, so they share this doubt times the sum of every doubt * dt since the last picture. The older link kept beside the new small doubt let the first pictures after a gap move a held
        // point by up to a metre; no link at all let none of the drift be taken back (6.7 cm at the end of a line became 12.4: simulated, 2026-12-28).
        const float dt = carried_us_ ? (last_us_ - carried_us_) * 1e-6f : 0.0f;
        carried_us_ = last_us_;
        drifted_ = dt > 0.0f ? drifted_ + sigma * dt : 0.0f;
        x_.ppv = y_.ppv = sigma * drifted_;
        guard(x_); guard(y_);
    }

    // A camera sample: the velocity at `capture_us`, with its variance. Returns
    // false, changing nothing, for a sample this cannot place: older than the
    // history, not newer than the last one, from the future, or not finite.
    bool correct(uint64_t capture_us, float vx, float vy, float var_x, float var_y) {
        if (!std::isfinite(vx) || !std::isfinite(vy) ||
            !std::isfinite(var_x) || !std::isfinite(var_y) || var_x <= 0.0f || var_y <= 0.0f ||
            std::fabs(vx) > cfg_.max_speed || std::fabs(vy) > cfg_.max_speed) return false;
        if (capture_us > last_us_ || capture_us <= last_capture_us_) return false;
        float then_x, then_y;
        if (!believedAt(capture_us, then_x, then_y)) return false;

        // The sample is about then, the state is about now. On the accelerometer
        // the two differ by the bias error integrated since: v_then = v_now + age * bias
        // (in errors), so the sample observes [0, 1, age] of the state, and the white
        // noise integrated over that age is not something it can speak for.
        const float age = (last_us_ - capture_us) * 1e-6f;
        const float h = (source_ == SOURCE_ACCEL) ? age : 0.0f;
        const float extra = (source_ == SOURCE_ACCEL)
                          ? cfg_.accel_noise * cfg_.accel_noise * age
                          : cfg_.model_noise * cfg_.model_noise * age;
        float dbx, dby;
        const float dx = update(x_, vx - then_x, var_x + extra, h, dbx);
        const float dy = update(y_, vy - then_y, var_y + extra, h, dby);
        // What was learnt about then is also true of every instant since: move
        // the remembered velocities too, or the next sample, which was captured
        // before this correction, would report the same error a second time.
        for (int i = 0; i < count_; ++i) {
            const int k = index(i);
            if (history_us_[k] < capture_us) continue;
            const float back = (source_ == SOURCE_ACCEL)
                             ? (last_us_ - history_us_[k]) * 1e-6f : 0.0f;
            history_x_[k] += dx + back * dbx;
            history_y_[k] += dy + back * dby;
        }
        last_capture_us_ = capture_us;
        last_sample_us_ = last_us_;
        carried_us_ = 0;                          // the next dark begins its own link
        return true;
    }

    float vx() const { return x_.v; }
    float vy() const { return y_.v; }
    float sigma(bool sway) const { return std::sqrt(sway ? y_.pvv : x_.pvv); }
    float bias(bool sway) const { return sway ? y_.bias : x_.bias; }

    // The accelerometer's bias is the sensor's own offset, not the leg's, so the next leg keeps
    // the one this estimator learnt. Its doubt grows by the bias walk over the gap, up to the
    // start value, which is what reset() gives. reset() alone starts both from nothing (arati-6xnn).
    void carryBias(const Estimator& last, uint64_t now_us) {
        const float dt = now_us > last.last_us_ ? (now_us - last.last_us_) * 1e-6f : 0.0f;
        const float walk = cfg_.bias_walk * cfg_.bias_walk * dt;
        carryAxis(x_, last.x_, walk);
        carryAxis(y_, last.y_, walk);
    }

    // Distance covered along a body axis since zeroDisplacement(), and how well
    // it is known (1 sigma, metres). The sigma only ever grows between zeroings:
    // a velocity sensor cannot say where the hull is, only refine how far it came.
    void zeroDisplacement() {
        for (Axis* a : {&x_, &y_}) { a->p = 0.0f; a->ppp = 0.0f; a->ppv = 0.0f; a->ppb = 0.0f; }
        drifted_ = 0.0f;
    }
    // Move the origin the displacement is counted from (a held point being
    // nudged); how well it is known does not change.
    void shiftDisplacement(float dx, float dy) { x_.p += dx; y_.p += dy; }
    float displacement(bool sway) const { return sway ? y_.p : x_.p; }
    float displacementSigma(bool sway) const {
        const float v = sway ? y_.ppp : x_.ppp;
        return v > 0.0f ? std::sqrt(v) : 0.0f;
    }
    Source source() const { return source_; }
    // Seconds since a camera sample was last accepted; a large number before the first.
    float blindSeconds() const {
        return last_sample_us_ ? (last_us_ - last_sample_us_) * 1e-6f : 1e9f;
    }

private:
    void carryAxis(Axis& a, const Axis& o, float walk) const {
        // One that never ran has a doubt of 0, which is not certainty: nothing was learnt.
        if (!std::isfinite(o.bias) || !std::isfinite(o.pbb) || !(o.pbb > 0.0f)) return;
        const float start = cfg_.bias_sigma0 * cfg_.bias_sigma0;
        a.bias = o.bias;
        a.pbb = o.pbb + walk < start ? o.pbb + walk : start;
    }
    void stepAccel(Axis& a, float accel, float dt) {
        a.p += a.v * dt;
        a.v += (accel - a.bias) * dt;
        // F = [[1, dt, 0], [0, 1, -dt], [0, 0, 1]]
        const Axis o = a;
        a.ppp = o.ppp + dt * (2.0f * o.ppv + dt * o.pvv);
        a.ppv = o.ppv + dt * (o.pvv - o.ppb - dt * o.pvb);
        a.ppb = o.ppb + dt * o.pvb;
        a.pvv = o.pvv + dt * (-2.0f * o.pvb + dt * o.pbb) + cfg_.accel_noise * cfg_.accel_noise * dt;
        a.pvb = o.pvb - dt * o.pbb;
        a.pbb = o.pbb + cfg_.bias_walk * cfg_.bias_walk * dt;
    }

    void stepModel(Axis& a, bool known, float accel, float drag, float demand, float dt) {
        if (!std::isfinite(demand)) demand = 0.0f;
        if (demand >  1.0f) demand =  1.0f;
        if (demand < -1.0f) demand = -1.0f;
        float f = 1.0f;
        a.p += a.v * dt;
        if (known) {
            // d(v')/dv = -2 * drag * |v|: the faster it goes, the faster an error dies.
            f = 1.0f - 2.0f * drag * std::fabs(a.v) * dt;
            if (f < 0.0f) f = 0.0f;
            a.v += (accel * demand - drag * a.v * std::fabs(a.v)) * dt;
        }
        // With no model the velocity is held and only its doubt grows.
        const float q = known ? cfg_.model_noise : 4.0f * cfg_.model_noise;
        // F = [[1, dt, 0], [0, f, 0], [0, 0, 1]]
        const Axis o = a;
        a.ppp = o.ppp + dt * (2.0f * o.ppv + dt * o.pvv);
        a.ppv = f * (o.ppv + dt * o.pvv);
        a.ppb = o.ppb + dt * o.pvb;
        a.pvv = f * f * o.pvv + q * q * dt;
        a.pvb = f * o.pvb;
    }

    // The steady demand that holds `speed` against drag: the feedforward a leg
    // needs, from the same two numbers. 0 when the model is unknown.
public:
    // The acceleration a full demand gives on that axis, m/s^2; 0 when unknown.
    float accelPerDemand(bool sway) const {
        return modelKnown(sway) ? (sway ? cfg_.accel_y : cfg_.accel_x) : 0.0f;
    }
    float holdingDemand(bool sway, float speed) const {
        if (!modelKnown(sway)) return 0.0f;
        const float accel = sway ? cfg_.accel_y : cfg_.accel_x;
        const float drag  = sway ? cfg_.drag_y  : cfg_.drag_x;
        return drag * speed * std::fabs(speed) / accel;
    }
private:

    // One scalar measurement, z = v + h * bias. Returns the change made to the
    // velocity, and through `dbias` the change made to the bias.
    float update(Axis& a, float innovation, float var, float h, float& dbias) {
        const float r = var > cfg_.sample_var_floor ? var : cfg_.sample_var_floor;
        // P H' for H = [0, 1, h]
        const float cp = a.ppv + h * a.ppb;
        const float cv = a.pvv + h * a.pvb;
        const float cb = a.pvb + h * a.pbb;
        const float s = cv + h * cb + r;
        const float kp = cp / s, kv = cv / s, kb = cb / s;
        const float dv = kv * innovation;
        dbias = kb * innovation;
        a.p += kp * innovation;
        a.v += dv;
        a.bias += dbias;
        const Axis o = a;
        a.ppp = o.ppp - kp * cp;
        a.ppv = o.ppv - kp * cv;
        a.ppb = o.ppb - kp * cb;
        a.pvv = o.pvv - kv * cv;
        a.pvb = o.pvb - kv * cb;
        a.pbb = o.pbb - kb * cb;
        if (a.ppp < 0.0f) a.ppp = 0.0f;
        if (a.pvv < 0.0f) a.pvv = 0.0f;
        if (a.pbb < 0.0f) a.pbb = 0.0f;
        guard(a);
        return dv;
    }

    void guard(Axis& a) const {
        if (!std::isfinite(a.p) || !std::isfinite(a.v) || !std::isfinite(a.bias) ||
            !std::isfinite(a.ppp) || !std::isfinite(a.ppv) || !std::isfinite(a.ppb) ||
            !std::isfinite(a.pvv) || !std::isfinite(a.pvb) || !std::isfinite(a.pbb)) {
            // Nothing is known any more, and the displacement least of all.
            a = Axis{};
            a.pvv = cfg_.velocity_sigma0 * cfg_.velocity_sigma0;
            a.pbb = cfg_.bias_sigma0 * cfg_.bias_sigma0;
            a.ppp = 1e6f;
            return;
        }
        if (a.v >  cfg_.max_speed) a.v =  cfg_.max_speed;
        if (a.v < -cfg_.max_speed) a.v = -cfg_.max_speed;
    }

    int index(int i) const { return (head_ + HISTORY_LEN - count_ + i) % HISTORY_LEN; }
    int newest() const { return (head_ + HISTORY_LEN - 1) % HISTORY_LEN; }

    void push(uint64_t now_us) {
        history_us_[head_] = now_us; history_x_[head_] = x_.v; history_y_[head_] = y_.v;
        head_ = (head_ + 1) % HISTORY_LEN;
        if (count_ < HISTORY_LEN) ++count_;
    }

    // The velocity this estimator held at `t`, between two remembered instants.
    bool believedAt(uint64_t t, float& vx, float& vy) const {
        if (count_ == 0 || t < history_us_[index(0)]) return false;
        for (int i = count_ - 1; i >= 0; --i) {
            const int k = index(i);
            if (history_us_[k] > t) continue;
            if (i == count_ - 1) {            // newer than the last remembered instant
                const float span = (float)(last_us_ - history_us_[k]);
                const float w = span > 0.0f ? (float)(t - history_us_[k]) / span : 0.0f;
                vx = history_x_[k] + w * (x_.v - history_x_[k]);
                vy = history_y_[k] + w * (y_.v - history_y_[k]);
                return true;
            }
            const int n = index(i + 1);
            const float span = (float)(history_us_[n] - history_us_[k]);
            const float w = span > 0.0f ? (float)(t - history_us_[k]) / span : 0.0f;
            vx = history_x_[k] + w * (history_x_[n] - history_x_[k]);
            vy = history_y_[k] + w * (history_y_[n] - history_y_[k]);
            return true;
        }
        return false;
    }

    Config cfg_;
    Axis x_, y_;
    uint64_t history_us_[HISTORY_LEN] = {};
    float history_x_[HISTORY_LEN] = {}, history_y_[HISTORY_LEN] = {};
    int head_ = 0, count_ = 0;
    uint64_t last_us_ = 0, last_sample_us_ = 0, last_capture_us_ = 0;
    uint64_t carried_us_ = 0;                     // the last tick another filter's speed was put in, 0 after a picture
    float drifted_ = 0.0f;                        // m: how far the place may have gone wrong by that speed since
    Source source_ = SOURCE_NONE;
};

}  // namespace velocity_estimator
