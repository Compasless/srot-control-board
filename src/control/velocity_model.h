#pragma once
// =============================================================================
//  control/velocity_model — the hull's velocity from what its thrusters did,
//  learned from the downward camera, for the moments the camera is not there.
//
//  The camera measures velocity over the floor about ten times a second, and it
//  drops out: a featureless patch, a blur, a re-anchor, a host restart. Between
//  samples the accelerometer alone integrates its bias into the velocity without
//  bound. A thrust model does not: drag pulls its velocity toward the speed the
//  thrust holds, so its error stays bounded however long the gap (the model-aided
//  INS of Hegrenaes and Hallingstad, and the motor-command inputs of DeepVL,
//  arXiv 2502.07726).
//
//  MODEL, per body axis (x forward, y starboard):
//      v' = a+ u+  +  a- u-  -  d1 v  -  d2 v|v|  +  b   (+ the yaw-rate term)
//  b is the current, an acceleration nothing on board pushes, fitted jointly
//  (see Learner::observe) and turned with the yaw rate as an earth-fixed flow is.
//  Without it a hold against a current reads its own thrust as motion: measured
//  in test_pos_hold, a 2.9 s camera gap left the hold 29 cm off for good.
//  u is the axis thrust input, u+ and u- its positive and negative parts, so a
//  thruster that pushes harder one way than the other is two numbers, not a
//  bias. Two inputs are learnt side by side: one from the measured RPM of each
//  thruster through the frame (what the propellers did, whatever the pack), one
//  from the demand sent to the mixer (always there, blind to pack sag and a
//  fouled propeller). RPM is used when every thruster on the axis reports it.
//
//  LEARNING, from the camera alone (owner 2026-12-20: no invented prior). Over an
//  interval between two camera samples, integrating the model gives
//      v2 - v1 - yaw term = a+ U+ + a- U- - d1 V1 - d2 V2
//  with U the integrated input and V the integrated speed terms, linear in the
//  four numbers: recursive least squares, weighted by the camera's own variance.
//  An axis is KNOWN only when the model has predicted the camera before seeing
//  it, interval after interval: the mean normalised one-step residual over the
//  last 32 excited intervals within bounds, both thrust coefficients positive.
//  Trust also needs a witness fit WITHOUT b to pass the same test, so a thrust
//  fault cannot be explained away as a current (test_velocity_model, fault).
//  A wrong motor direction gives a negative coefficient and the model never
//  becomes known, so it refuses rather than steering backwards.
//
//  WHAT IT GIVES. A body velocity per axis and its variance, re-anchored at every
//  camera sample and carried by the model between them. Its variance grows with
//  the model's measured residual and is damped by drag, so in a long gap it
//  settles at a bound instead of growing without one.
//
//  Pure: <cmath> and <cstdint>, no clock, no globals. Time is the caller's board
//  clock in microseconds, so test/native/ runs the lines the board runs.
// =============================================================================
#include <cmath>
#include <cstdint>

namespace velocity_model {

// One input channel's learner and its coefficients, for one body axis.
class Learner {
public:
    static constexpr int N = 5;               // a+, a-, d1, d2, and the current b
    static constexpr int WINDOW = 32;         // excited intervals the residual test reads
    static constexpr int MIN_EXCITED = 40;    // intervals before anything is believed

    void reset() {
        for (int i = 0; i < N; ++i) {
            theta_[i] = 0.0f;
            for (int j = 0; j < N; ++j) P_[i][j] = (i == j) ? P0 : 0.0f;
        }
        P_[B][B] = with_current_ ? DIST_VAR0 : 0.0f;
        excited_ = 0; pos_seen_ = 0; neg_seen_ = 0;
        for (float& r : nis_) r = 0.0f;
        nis_head_ = 0; nis_count_ = 0;
        unit_ = 1.0f; unit_count_ = 0;
        q2_ = q2_avg_ = Q2_START;
        clearScores();
    }

    // One camera interval. U+ and U- are the integrated input parts, V1 and V2 the
    // integrated v and v|v|, dv the velocity change the camera saw with the yaw
    // term removed, var its variance, T the interval in seconds.
    //
    // THE CURRENT. A current is an acceleration the thrust and drag terms do not
    // explain, b, fitted here jointly with them: at a steady speed it is nearly
    // collinear with drag, and in a hold with the thrust, so two separate
    // estimators would split the ambiguity wrongly (measured: the drag fit went
    // past DRAG_SLACK and the model stopped carrying). One fit and one covariance
    // share it. b is a random walk, Q_DIST per second, so a current that changes
    // is followed; it is body-frame and the Model turns it with the yaw rate.
    void observe(float Up, float Un, float V1, float V2, float dv, float var, float T) {
        if (!(T > 0.0f) || !std::isfinite(dv) || !(var > 0.0f)) return;
        const float phi[N] = {Up, Un, -V1, -V2, with_current_ ? T : 0.0f};
        for (float p : phi) if (!std::isfinite(p)) return;
        const bool thrust = std::fabs(Up) + std::fabs(Un) > EXCITE_U * T;
        const bool moving = std::fabs(V1) > EXCITE_V * T;
        if (with_current_) {
            P_[B][B] += Q_DIST * T;
            capCurrentVar();
        }
        // A still, unpushed hull says nothing of the hull's coefficients, but it
        // does say the current is what holds it still: only b may learn from it.
        const bool excited = thrust || moving;
        // Innovation before the update: the honest test of what the model knew.
        float pred = 0.0f, Pphi[N];
        for (int i = 0; i < N; ++i) {
            pred += theta_[i] * phi[i];
            Pphi[i] = 0.0f;
            for (int j = 0; j < N; ++j) Pphi[i] += P_[i][j] * phi[j];
        }
        const float innov = dv - pred;
        float s_theta = 0.0f;
        for (int i = 0; i < N; ++i) s_theta += phi[i] * Pphi[i];
        // The model's own error over the interval, learnt from these residuals.
        const float r = var + q2_ * T;
        const float s = s_theta + r;
        if (excited) record(innov * innov / s);
        if (excited) for (int i = 0; i < SCORED; ++i) {
            miss_[i] = SCORE_KEEP * miss_[i] + phi[i] * innov / s;
            info_[i] = SCORE_KEEP * info_[i] + phi[i] * phi[i] / s;
        }
        // q2: what the residual says beyond the camera and the parameter doubt.
        // Averaged unclamped, so the floor does not bias it upward; clamped on use.
        if (excited) {
            const float excess = (innov * innov - var - s_theta) / T;
            q2_avg_ += Q2_RATE * (excess - q2_avg_);
            q2_ = q2_avg_ > Q2_FLOOR ? q2_avg_ : Q2_FLOOR;
        }
        for (int i = 0; i < N; ++i) theta_[i] += Pphi[i] * innov / s;
        for (int i = 0; i < N; ++i)
            for (int j = 0; j < N; ++j) P_[i][j] -= Pphi[i] * Pphi[j] / s;
        clampCurrent();
        if (!excited) return;                 // b learnt; the hull's terms barely moved
        forget();
        capCurrentVar();
        if (excited_ < 1000000) ++excited_;
        if (Up > EXCITE_U * T) ++pos_seen_;
        if (Un < -EXCITE_U * T) ++neg_seen_;
    }

    // The mean normalised residual of the last WINDOW excited intervals. Near 1
    // when the model and its stated noise agree with the camera.
    float meanNis() const {
        if (!nis_count_) return 1e9f;
        float s = 0.0f;
        for (int i = 0; i < nis_count_; ++i) s += nis_[i];
        return s / nis_count_;
    }

    // Known for an input of this sign: enough intervals, the residuals honest, the
    // coefficient positive and seen excited, drag not negative.
    bool known(float u) const {
        if (excited_ < MIN_EXCITED || nis_count_ < WINDOW || meanNis() > NIS_MAX) return false;
        if (theta_[2] < -DRAG_SLACK || theta_[3] < -DRAG_SLACK) return false;
        if (u > 0.0f) return theta_[0] > 0.0f && pos_seen_ >= MIN_SIGN && relSigma(0) < REL_SIGMA_MAX;
        if (u < 0.0f) return theta_[1] > 0.0f && neg_seen_ >= MIN_SIGN && relSigma(1) < REL_SIGMA_MAX;
        return true;                          // no thrust: drag alone, already checked
    }
    // Fitted on enough excited intervals to predict from (known() also needs it honest).
    // The witness fit: the same terms without the current, so a thrust fault
    // cannot be explained away as one (the Model's trust needs both fits).
    void withoutCurrent() { with_current_ = false; reset(); }
    bool fitted() const { return excited_ >= MIN_EXCITED && nis_count_ >= WINDOW; }
    // A wrong motor direction or input sign: learnt, honest, and pushing backwards.
    bool reversed() const {
        return excited_ >= MIN_EXCITED && nis_count_ >= WINDOW &&
               ((pos_seen_ >= MIN_SIGN && theta_[0] < 0.0f && relSigma(0) < REL_SIGMA_MAX) ||
                (neg_seen_ >= MIN_SIGN && theta_[1] < 0.0f && relSigma(1) < REL_SIGMA_MAX));
    }

    // v' for an input and a speed, drag clamped at zero so a noisy fit cannot
    // accelerate a coasting hull.
    float accel(float u, float v) const {
        const float a = u > 0.0f ? theta_[0] * u : theta_[1] * u;
        return a - damping1() * v - damping2() * v * std::fabs(v) + theta_[B];
    }
    // The current as a body-frame acceleration (m/s^2), its variance, and the
    // Model's turn of it as the hull yaws.
    float current() const { return theta_[B]; }
    float currentVar() const { return P_[B][B]; }
    void setCurrent(float b) { theta_[B] = b; clampCurrent(); }
    // d(v')/dv: how fast an error in the velocity dies.
    float damping(float v) const { return damping1() + 2.0f * damping2() * std::fabs(v); }
    float processNoise2() const { return q2_; }

    // A CHANGED THRUSTER. The residual's size says something is wrong, not what, and
    // q2 absorbs it. Its sign against each term says which number moved: a miss that
    // keeps leaning the way the forward thrust does is the forward coefficient. The
    // score is that sum over its own standard deviation, squared: about 1 when the
    // number is right. One fit alone misreads: this one can call a weak thruster a
    // current, and the witness can call a current a weak thruster. Both must lean the
    // same way (test_velocity_model, changed thruster and changed current).
    static constexpr int SCORED = 3;              // a+, a-, d1
    bool changed(int i, const Learner& with_current) const {
        return excited_ >= MIN_EXCITED && miss_[i] * miss_[i] > CHANGED * info_[i] &&
               with_current.miss_[i] * miss_[i] > 0.0f &&
               with_current.miss_[i] * with_current.miss_[i] > AGREES * with_current.info_[i];
    }
    // Doubt those numbers by half their size, so the next samples teach them again.
    // The rest of the fit, and its covariance, stay as they were.
    void doubt(const bool which[SCORED]) {
        for (int i = 0; i < SCORED; ++i) if (which[i]) {
            const float d = REOPEN * std::fabs(theta_[i]);
            P_[i][i] += d * d;
        }
        clearScores();
        ++reopened_;
    }
    int reopened() const { return reopened_; }
    float coefficient(int i) const { return theta_[i]; }
    int excited() const { return excited_; }

private:
    // Forget slowly, only when excited, and only while the thrust and drag numbers
    // stay sharp. A steady cruise, or a hold against a current, measures one combination
    // of the numbers and says nothing of the rest: dividing all of P by LAMBDA there
    // grew the doubt without end, and capping its diagonal alone made P indefinite.
    // After about 25 minutes the numbers reached 1e12 and the model was lost
    // (20 of 20 seeds). A pause keeps everything learnt, and new samples still teach.
    // A changed thruster does not wait for this: see changed().
    // FORGET_SIGMA is a share of each thrust number, FORGET_DRAG an absolute sigma:
    // without the second the witness's drag drifted negative and the axis was unknown
    // for a third of a two hour cruise.
    void forget() {
        for (int i = 0; i < 4; ++i) {
            const float most = i < 2 ? FORGET_SIGMA * std::fabs(theta_[i]) : FORGET_DRAG;
            if (P_[i][i] < P0 && std::sqrt(P_[i][i] / LAMBDA) > most) return;
        }
        for (int i = 0; i < N; ++i)
            for (int j = 0; j < N; ++j) P_[i][j] /= LAMBDA;
        for (int i = 0; i < N; ++i) capVar(i, P0);
    }
    void clearScores() { for (int i = 0; i < SCORED; ++i) miss_[i] = info_[i] = 0.0f; }
    static constexpr float FORGET_SIGMA = 0.05f;
    static constexpr float FORGET_DRAG = 0.12f;
    // Chosen by rule on simulated hulls: no case worse than without changed(), then the
    // least time spent trusted and wrong (arati_ws measured-bars 144).
    static constexpr float CHANGED = 6.0f, AGREES = 4.0f;
    static constexpr float SCORE_KEEP = 0.985f;   // per interval: about 67 of them
    static constexpr float REOPEN = 0.5f;
    static constexpr float P0 = 100.0f;
    static constexpr float LAMBDA = 0.998f;
    static constexpr float EXCITE_U = 0.05f;
    static constexpr float EXCITE_V = 0.05f;      // m/s
    static constexpr float Q2_START = 0.01f;      // (m/s)^2 per s until measured
    static constexpr float Q2_FLOOR = 1e-5f;
    static constexpr float Q2_RATE = 0.005f;     // slow, so a sudden change shows as residual before it is absorbed
    static constexpr float NIS_MAX = 3.0f;
    static constexpr float REL_SIGMA_MAX = 0.1f;
    static constexpr float DRAG_SLACK = 0.05f;
    static constexpr int MIN_SIGN = 10;

    float damping1() const { return theta_[2] > 0.0f ? theta_[2] : 0.0f; }
    float damping2() const { return theta_[3] > 0.0f ? theta_[3] : 0.0f; }
    static constexpr int B = 4;
    // Prior sigma 0.5 m/s^2 (a hull whose full thrust is about 1 m/s^2 cannot
    // hold against more), clamped there. Q_DIST, the current's random walk, was
    // chosen by rule: of the values that pass every check in test_velocity_model
    // (1e-4 and 3e-4; 1e-3 fails the NEES band), the smallest worst hold drift in
    // test_pos_hold's camera gaps (3e-4: 3.4 cm at 1 s, 21.9 cm at 2.9 s, over
    // still water, steady, arriving, ramping and diagonal currents).
    static constexpr float DIST_VAR0 = 0.25f, DIST_MAX = 0.5f;
#ifndef VM_Q_DIST
    static constexpr float Q_DIST = 3e-4f;
#else
    static constexpr float Q_DIST = VM_Q_DIST;
#endif
    // Cap a variance by scaling its row and column together: a congruence, so P
    // stays positive semi-definite (capping the diagonal alone broke it, measured).
    void capVar(int n, float most) {
        if (!(P_[n][n] > most)) return;
        const float k = std::sqrt(most / P_[n][n]);
        for (int i = 0; i < N; ++i) { P_[n][i] *= k; P_[i][n] *= k; }
    }
    void capCurrentVar() { capVar(B, DIST_VAR0); }
    void clampCurrent() {
        if (!std::isfinite(theta_[B])) theta_[B] = 0.0f;
        if (theta_[B] > DIST_MAX) theta_[B] = DIST_MAX;
        if (theta_[B] < -DIST_MAX) theta_[B] = -DIST_MAX;
    }
    // The doubt of a number as a part of it, by what the residuals say of the noise and not by what the camera claims:
    // the variance of unit weight, as in any least squares. Arati claims 2.6 cm/s and is about 1 off, so P was five times
    // too large, and a push ahead known to 5 % was called 12 and not trusted for two minutes and more (simulated, 2026-12-26).
    // So many residuals say it only so well: what counts is the 95 % upper bound of their mean (chi-square, 1 + 3.3/sqrt(n): 1.6 for
    // 32, 1.3 for the 127 of a mean that forgets by UNIT_RATE). Taken as they came, 32 of them kept a fit trusted after ten seconds of a
    // bad camera. Never below UNIT_LEAST, and never up: known() judges that itself, over WINDOW.
    float relSigma(int i) const {
        const float t = std::fabs(theta_[i]), unit = unit_ * (1.0f + 3.3f / std::sqrt(float(unit_count_ > 0 ? unit_count_ : 1)));
        const float scale = unit >= 1.0f ? 1.0f : unit > UNIT_LEAST ? unit : UNIT_LEAST;
        return t > 0.0f ? std::sqrt(P_[i][i] > 0.0f ? scale * P_[i][i] : 0.0f) / t : 1e9f;
    }
    static constexpr float UNIT_LEAST = 0.15f, UNIT_RATE = 1.0f / 64.0f;
    static constexpr int UNIT_MOST = 127;        // residuals such a mean is worth
    float unit_ = 1.0f;
    int unit_count_ = 0;
    void record(float nis) {
        if (unit_count_ < UNIT_MOST) ++unit_count_;
        const float take = 1.0f / unit_count_;
        unit_ += (take > UNIT_RATE ? take : UNIT_RATE) * (nis - unit_);
        nis_[nis_head_] = nis;
        nis_head_ = (nis_head_ + 1) % WINDOW;
        if (nis_count_ < WINDOW) ++nis_count_;
    }

    bool with_current_ = true;
    float theta_[N] = {};
    float P_[N][N] = {};
    float miss_[SCORED] = {}, info_[SCORED] = {};
    int reopened_ = 0;
    float nis_[WINDOW] = {};
    int nis_head_ = 0, nis_count_ = 0;
    int excited_ = 0, pos_seen_ = 0, neg_seen_ = 0;
    float q2_ = Q2_START, q2_avg_ = Q2_START;
};

// After both fits of one input have seen an interval: a number both say has changed
// is doubted in both, so it is learnt again in seconds instead of forgotten in minutes.
inline void relearnChanged(Learner& fit, Learner& witness) {
    bool which[Learner::SCORED], any = false;
    for (int i = 0; i < Learner::SCORED; ++i) {
        which[i] = witness.changed(i, fit);
        any = any || which[i];
    }
    if (any) { fit.doubt(which); witness.doubt(which); }
}

// The model velocity: both axes, both inputs, the camera re-anchoring it.
class Model {
public:
    enum Input : uint8_t { INPUT_RPM = 0, INPUT_DEMAND = 1, INPUTS = 2 };
    // What carries an axis now, best first. COAST: nothing pushes the axis and no
    // thrust model is learnt, so the velocity is held, because drag can only slow
    // the hull. NONE: the axis is pushed by an input nothing has learnt; the
    // velocity is held and its variance grows fast.
    enum Source : uint8_t {
        SOURCE_NONE = 0, SOURCE_CAMERA = 1, SOURCE_RPM = 2, SOURCE_DEMAND = 3, SOURCE_COAST = 4,
    };
    static constexpr int HISTORY_LEN = 64;
    static constexpr uint32_t HISTORY_STEP_US = 10000;
    static constexpr float MIN_INTERVAL_S = 0.2f;   // camera pairs closer than this teach noise

    void reset(uint64_t now_us) {
        for (auto& axis : learn_) for (auto& l : axis) l.reset();
        for (auto& axis : witness_) for (auto& l : axis) l.withoutCurrent();
        for (auto& a : axis_) a = AxisState{};
        acc_ = Snapshot{};
        head_ = count_ = 0;
        last_us_ = now_us;
        last_camera_us_ = anchor_us_ = 0;
        anchor_ = Snapshot{};
        anchor_v_[0] = anchor_v_[1] = 0.0f;
        anchor_var_ = 0.0f;
        anchored_ = false;
        anchored_once_[0] = anchored_once_[1] = false;
        last_rpm_us_ = 0; last_rpm_[0] = last_rpm_[1] = 0.0f;
        push(now_us);
    }

    // One control tick. u_rpm: the axis inputs from measured RPM, valid only with
    // rpm_ok. u_demand: the surge and sway demands sent to the mixer. yaw_rate in
    // rad/s, clockwise from above positive, like the estimator.
    void tick(uint64_t now_us, bool rpm_ok, float ux_rpm, float uy_rpm,
              float ux_demand, float uy_demand, float yaw_rate) {
        if (now_us <= last_us_) return;
        float dt = (now_us - last_us_) * 1e-6f;
        last_us_ = now_us;
        if (dt > 0.1f) dt = 0.1f;
        if (!std::isfinite(yaw_rate)) yaw_rate = 0.0f;
        rpm_ok = rpm_ok && std::isfinite(ux_rpm) && std::isfinite(uy_rpm);
        // ESC telemetry drops frames (a CRC error, a busy link). A propeller cannot
        // change speed much in RPM_HOLD_US, so a short hole holds the last input.
        if (rpm_ok) {
            last_rpm_us_ = now_us; last_rpm_[0] = ux_rpm; last_rpm_[1] = uy_rpm;
        } else if (last_rpm_us_ && now_us - last_rpm_us_ <= RPM_HOLD_US) {
            rpm_ok = true; ux_rpm = last_rpm_[0]; uy_rpm = last_rpm_[1];
        }
        if (!std::isfinite(ux_demand)) ux_demand = 0.0f;
        if (!std::isfinite(uy_demand)) uy_demand = 0.0f;
        // Integrals for the learner, kept against time so a late camera sample can
        // be matched to the inputs of the instants it spans.
        accumulate(acc_.u[INPUT_DEMAND], ux_demand, uy_demand, dt);
        if (rpm_ok) accumulate(acc_.u[INPUT_RPM], ux_rpm, uy_rpm, dt);
        else acc_.rpm_missing += dt;
        acc_.yaw += yaw_rate * dt;
        for (int in = 0; in < INPUTS; ++in) {       // the current turns like a velocity
            const float b0 = learn_[0][in].current(), b1 = learn_[1][in].current();
            learn_[0][in].setCurrent(b0 + yaw_rate * b1 * dt);
            learn_[1][in].setCurrent(b1 - yaw_rate * b0 * dt);
        }
        const float u_rpm[2] = {ux_rpm, uy_rpm}, u_dem[2] = {ux_demand, uy_demand};
        const float v0[2] = {axis_[0].v, axis_[1].v};
        const float turn[2] = {yaw_rate * v0[1], -yaw_rate * v0[0]};
        const bool blind_now = blind(now_us);
        for (int k = 0; k < 2; ++k) {
            AxisState& a = axis_[k];
            const Input in = rpm_ok && known(k, INPUT_RPM, u_rpm[k]) ? INPUT_RPM
                           : known(k, INPUT_DEMAND, u_dem[k]) ? INPUT_DEMAND : INPUTS;
            if (in != INPUTS) {
                const Learner& l = learn_[k][in];
                const float u = in == INPUT_RPM ? u_rpm[k] : u_dem[k];
                a.v += (l.accel(u, v0[k]) + turn[k]) * dt;
                a.var = stepVar(a.var, l.damping(v0[k]), a.q2, dt);
                a.carried = true;
            } else if (unforced(k, rpm_ok, u_rpm[k], u_dem[k])) {
                // Nothing pushes this axis. Drag only slows a hull, so the held
                // velocity is wrong by at most what drag takes off it: sigma grows
                // by D_MAX |v| per second, for 1/D_MAX seconds, at most |v| in all.
                // The disturbance (current, turn coupling, cross-flow) is q2_coast,
                // measured by this axis's own innovations while the camera saw it.
                a.v += turn[k] * dt;
                if (!a.coasting) a.coast_t = 0.0f;
                float s = std::sqrt(a.var);
                if (a.coast_t * D_MAX < 1.0f) s += D_MAX * std::fabs(a.v) * dt;
                a.var = s * s + a.q2_coast * dt;
                a.coast_t += dt;
                a.coasting = true;
                a.carried = false;
            } else {
                a.v += turn[k] * dt;
                a.var += UNKNOWN_Q2 * dt;
                a.carried = false;
                a.coasting = false;
            }
            if (in != INPUTS) a.coasting = false;
            if (a.var > UNANCHORED_VAR) a.var = UNANCHORED_VAR;
            if (blind_now)
                a.source = in == INPUT_RPM ? SOURCE_RPM : in == INPUT_DEMAND ? SOURCE_DEMAND
                         : a.coasting ? SOURCE_COAST : SOURCE_NONE;
        }
        guard();
        if (now_us - history_[newest()].t_us >= HISTORY_STEP_US) push(now_us);
    }

    // A camera sample: body velocity at capture_us and its variance. Re-anchors the
    // model velocity and, against the previous anchor, teaches the learners.
    bool camera(uint64_t capture_us, float vx, float vy, float var_x, float var_y) {
        if (!std::isfinite(vx) || !std::isfinite(vy) || !(var_x > 0.0f) || !(var_y > 0.0f) ||
            capture_us > last_us_ || capture_us <= last_camera_us_) return false;
        Snapshot then;
        if (!at(capture_us, then)) return false;
        const float v[2] = {vx, vy};
        const float var[2] = {var_x, var_y};
        const float T = anchored_ ? (capture_us - anchor_us_) * 1e-6f : 0.0f;
        if (anchored_ && T >= MIN_INTERVAL_S && T <= HISTORY_LEN * HISTORY_STEP_US * 1e-6f)
            learnInterval(then, T, v, var);
        // A pair too close to teach keeps the older anchor for the learner.
        if (!anchored_ || T >= MIN_INTERVAL_S) {
            anchor_us_ = capture_us;
            anchor_ = then;
            anchor_v_[0] = vx; anchor_v_[1] = vy;
            anchor_var_ = var_x > var_y ? var_x : var_y;
            anchored_ = true;
        }
        reanchor(capture_us, then, v, var);
        return true;
    }

    float vx() const { return axis_[0].v; }
    float vy() const { return axis_[1].v; }
    float sigmaX() const { return std::sqrt(axis_[0].var); }
    float sigmaY() const { return std::sqrt(axis_[1].var); }
    Source source(int axis) const { return axis_[axis].source; }
    float propagationNoise2(int axis) const { return axis_[axis].q2; }
    bool blind(uint64_t now_us) const {
        return !last_camera_us_ || now_us - last_camera_us_ > CAMERA_FRESH_US;
    }
    float blindSeconds(uint64_t now_us) const {
        return last_camera_us_ ? (now_us - last_camera_us_) * 1e-6f : 1e9f;
    }
    // Whether the model can carry this axis now: a learnt input, or nothing
    // pushing an axis the camera has measured.
    bool carries(int axis, bool rpm_ok, float u_rpm, float u_demand) const {
        return (rpm_ok && known(axis, INPUT_RPM, u_rpm)) || known(axis, INPUT_DEMAND, u_demand) ||
               unforced(axis, rpm_ok, u_rpm, u_demand);
    }
    const Learner& learner(int axis, Input in) const { return learn_[axis][in]; }
    // What the hull should be gaining at a speed, along its axes and with the turning term out, and how fast an error in the speed dies.
    // False when either axis is pushed by something not learnt.
    bool gains(bool rpm_ok, const float u_rpm[2], const float u_demand[2], const float v[2], float f[2], float d[2]) const {
        for (int k = 0; k < 2; ++k) {
            const Input in = rpm_ok && known(k, INPUT_RPM, u_rpm[k]) ? INPUT_RPM : known(k, INPUT_DEMAND, u_demand[k]) ? INPUT_DEMAND : INPUTS;
            if (in == INPUTS) return false;
            f[k] = learn_[k][in].accel(in == INPUT_RPM ? u_rpm[k] : u_demand[k], v[k]);
            d[k] = learn_[k][in].damping(v[k]);
        }
        return true;
    }
    // The current on an axis from the fit that carries it, if that fit predicts.
    bool currentOf(int k, float& b, float& sigma) const {
        const Learner& l = learn_[k][learn_[k][INPUT_RPM].excited() >= learn_[k][INPUT_DEMAND].excited() ? INPUT_RPM : INPUT_DEMAND];
        if (!l.fitted()) return false;
        b = l.current();
        sigma = std::sqrt(l.currentVar() > 0.0f ? l.currentVar() : 0.0f);
        return true;
    }
    // Trusted to carry an input of this sign: the fit with the current and the
    // witness without it both honest (a fault fails the witness; a current the
    // witness tolerates is carried by the better fit).
    bool known(int axis, Input in, float u) const {
        return learn_[axis][in].known(u) && witness_[axis][in].known(u);
    }
    Learner& learner(int axis, Input in) { return learn_[axis][in]; }

private:
    static constexpr float UNANCHORED_VAR = 1.0f;       // (m/s)^2: a velocity nobody vouches for
    static constexpr float UNKNOWN_Q2 = 0.25f;          // (m/s)^2 per s with no model
    static constexpr float MAX_SPEED = 3.0f;
    static constexpr uint64_t CAMERA_FRESH_US = 150000;
    static constexpr uint64_t RPM_HOLD_US = 50000;
    static constexpr float Q2_PROP_START = 0.01f;
    static constexpr float Q2_PROP_MIN = 1e-5f, Q2_PROP_MAX = 0.25f;
    static constexpr float Q2_PROP_RATE = 0.02f;
    static constexpr float U_IDLE = 0.05f;      // an input below this pushes nothing
    static constexpr float D_MAX = 1.0f;        // 1/s: the fastest drag slows a coasting hull

    // q2: the model's propagation noise on this axis, (m/s)^2 per s, adapted so its
    // own innovations at each camera sample are as large as it says they are.
    struct AxisState {
        float v = 0.0f, var = UNANCHORED_VAR, q2 = Q2_PROP_START;
        float q2_coast = Q2_PROP_START;   // the same, while the axis coasts
        float coast_t = 0.0f;             // s since the drag doubt began
        Source source = SOURCE_NONE;
        bool carried = false;   // a known model carried the axis since the last sample
        bool coasting = false;  // nothing pushed it since the last sample
    };
    struct Integrals { float up[2] = {0, 0}, un[2] = {0, 0}; };
    struct Snapshot {
        uint64_t t_us = 0;
        Integrals u[INPUTS];
        float rpm_missing = 0;  // seconds without RPM, integrated
        float yaw = 0;          // integrated yaw rate, rad
        float v[2] = {0, 0};    // model velocity then
        float var[2] = {UNANCHORED_VAR, UNANCHORED_VAR};
    };

    static void accumulate(Integrals& I, float ux, float uy, float dt) {
        const float u[2] = {ux, uy};
        for (int k = 0; k < 2; ++k) {
            if (u[k] > 0.0f) I.up[k] += u[k] * dt; else I.un[k] += u[k] * dt;
        }
    }
    static float stepVar(float var, float damping, float q2, float dt) {
        float f = 1.0f - damping * dt;
        if (f < 0.0f) f = 0.0f;
        return f * f * var + q2 * dt;
    }

    void learnInterval(const Snapshot& then, float T, const float v[2], const float var[2]) {
        // The camera's velocity is taken as linear across the interval, so the
        // integrated speed terms are trapezoids of the two samples.
        const float dyaw = then.yaw - anchor_.yaw;
        const float mean[2] = {0.5f * (anchor_v_[0] + v[0]), 0.5f * (anchor_v_[1] + v[1])};
        const float turn[2] = {dyaw * mean[1], -dyaw * mean[0]};
        const bool rpm_whole = then.rpm_missing - anchor_.rpm_missing < 1e-4f;
        for (int k = 0; k < 2; ++k) {
            const float sq = 0.5f * (anchor_v_[k] * std::fabs(anchor_v_[k]) + v[k] * std::fabs(v[k]));
            const float dv = v[k] - anchor_v_[k] - turn[k];
            for (int in = 0; in < INPUTS; ++in) {
                if (in == INPUT_RPM && !rpm_whole) continue;
                const float Up = then.u[in].up[k] - anchor_.u[in].up[k];
                const float Un = then.u[in].un[k] - anchor_.u[in].un[k];
                learn_[k][in].observe(Up, Un, mean[k] * T, sq * T, dv, var[k] + anchor_var_, T);
                witness_[k][in].observe(Up, Un, mean[k] * T, sq * T, dv, var[k] + anchor_var_, T);
                relearnChanged(learn_[k][in], witness_[k][in]);
            }
        }
    }

    // The learner whose drag carries an error at capture to now: the better taught.
    Input carrierInput(int k) const {
        return learn_[k][INPUT_RPM].excited() >= learn_[k][INPUT_DEMAND].excited() ? INPUT_RPM : INPUT_DEMAND;
    }
    const Learner& carrier(int k) const { return learn_[k][carrierInput(k)]; }
    bool unforced(int k, bool rpm_ok, float u_rpm, float u_demand) const {
        return anchored_once_[k] && std::fabs(u_demand) < U_IDLE && (!rpm_ok || std::fabs(u_rpm) < U_IDLE);
    }

    float decay(int k, float v, float age) const {
        const Learner& l = carrier(k);
        return known(k, carrierInput(k), 0.0f) ? std::exp(-l.damping(v) * age) : 1.0f;
    }

    void reanchor(uint64_t capture_us, const Snapshot& then, const float v[2], const float var[2]) {
        // The camera and the model are two estimates of the velocity at capture:
        // blend them by their variances, then carry the correction to now through
        // the model's own dynamics, where an error at capture decays with drag.
        const float age = (last_us_ - capture_us) * 1e-6f;
        for (int k = 0; k < 2; ++k) {
            AxisState& a = axis_[k];
            const float innov = v[k] - then.v[k];
            const float S = then.var[k] + var[k];
            // Adapt the propagation noise from what the model just predicted.
            float& q2a = a.carried ? a.q2 : a.q2_coast;
            if ((a.carried || a.coasting) && anchored_once_[k]) {
                q2a *= 1.0f + Q2_PROP_RATE * (innov * innov / S - 1.0f);
                if (q2a < Q2_PROP_MIN) q2a = Q2_PROP_MIN;
                if (q2a > Q2_PROP_MAX) q2a = Q2_PROP_MAX;
            }
            anchored_once_[k] = true;
            const float gain = then.var[k] / S;
            const float delta = gain * innov;
            const float after = (1.0f - gain) * then.var[k];
            const float g = decay(k, v[k], age);
            const float q2 = a.carried ? a.q2 : a.coasting ? a.q2_coast : UNKNOWN_Q2;
            a.coast_t = 0.0f;           // re-measured: the drag doubt starts again
            a.v += delta * g;
            a.var = after * g * g + q2 * age;
            a.source = SOURCE_CAMERA;
            // The remembered velocities after capture move too, or the next sample,
            // captured before this correction arrived, would report it again.
            for (int i = 0; i < count_; ++i) {
                Snapshot& s = history_[index(i)];
                if (s.t_us < capture_us) continue;
                const float da = (s.t_us - capture_us) * 1e-6f;
                const float gs = decay(k, v[k], da);
                s.v[k] += delta * gs;
                s.var[k] = after * gs * gs + q2 * da;
            }
        }
        last_camera_us_ = capture_us;
        guard();
    }

    void guard() {
        for (AxisState& a : axis_) {
            if (!std::isfinite(a.v) || !std::isfinite(a.var)) { a.v = 0.0f; a.var = UNANCHORED_VAR; }
            if (a.v > MAX_SPEED) a.v = MAX_SPEED;
            if (a.v < -MAX_SPEED) a.v = -MAX_SPEED;
        }
    }

    int index(int i) const { return (head_ + HISTORY_LEN - count_ + i) % HISTORY_LEN; }
    int newest() const { return (head_ + HISTORY_LEN - 1) % HISTORY_LEN; }
    Snapshot current() const {
        Snapshot s = acc_;
        s.t_us = last_us_;
        s.v[0] = axis_[0].v; s.v[1] = axis_[1].v;
        s.var[0] = axis_[0].var; s.var[1] = axis_[1].var;
        return s;
    }
    void push(uint64_t now_us) {
        Snapshot s = current();
        s.t_us = now_us;
        history_[head_] = s;
        head_ = (head_ + 1) % HISTORY_LEN;
        if (count_ < HISTORY_LEN) ++count_;
    }
    // The integrals and model velocity at t, between two remembered instants.
    bool at(uint64_t t, Snapshot& out) const {
        if (!count_ || t < history_[index(0)].t_us) return false;
        for (int i = count_ - 1; i >= 0; --i) {
            const Snapshot& a = history_[index(i)];
            if (a.t_us > t) continue;
            const Snapshot b = (i == count_ - 1) ? current() : history_[index(i + 1)];
            const float span = float(b.t_us - a.t_us);
            const float w = span > 0.0f ? float(t - a.t_us) / span : 0.0f;
            auto L = [w](float x, float y) { return x + w * (y - x); };
            out = Snapshot{};
            out.t_us = t;
            for (int in = 0; in < INPUTS; ++in)
                for (int k = 0; k < 2; ++k) {
                    out.u[in].up[k] = L(a.u[in].up[k], b.u[in].up[k]);
                    out.u[in].un[k] = L(a.u[in].un[k], b.u[in].un[k]);
                }
            // A gap anywhere in the step counts whole: RPM is either there or not.
            out.rpm_missing = b.rpm_missing;
            out.yaw = L(a.yaw, b.yaw);
            for (int k = 0; k < 2; ++k) { out.v[k] = L(a.v[k], b.v[k]); out.var[k] = L(a.var[k], b.var[k]); }
            return true;
        }
        return false;
    }

    Learner learn_[2][INPUTS];
    Learner witness_[2][INPUTS];   // no current term: what a thrust fault cannot hide from
    AxisState axis_[2];
    Snapshot acc_;
    Snapshot history_[HISTORY_LEN];
    int head_ = 0, count_ = 0;
    uint64_t last_us_ = 0, last_camera_us_ = 0, anchor_us_ = 0;
    Snapshot anchor_;
    float anchor_v_[2] = {0, 0};
    float anchor_var_ = 0;
    bool anchored_ = false;
    bool anchored_once_[2] = {false, false};
    uint64_t last_rpm_us_ = 0;
    float last_rpm_[2] = {0, 0};
};

// The axis inputs from measured RPM, through a geometric frame. Thrust grows with
// rpm|rpm|, so that is the input, scaled to order one at `rpm_ref`. Every thruster
// with a component on an axis must report, or that axis has no RPM input.
// Body axes here: frames.h pushes x right, y forward; the model's x is forward.
template <typename Frame>
bool rpmInputs(const Frame& f, const float* direction, const int16_t* rpm, uint32_t valid_mask,
               float rpm_ref, float& u_forward, float& u_right) {
    u_forward = u_right = 0.0f;
    if (!(rpm_ref > 0.0f)) return false;
    for (int i = 0; i < f.n; ++i) {
        const float fwd = f.t[i].axis[1], right = f.t[i].axis[0];
        if (std::fabs(fwd) < 1e-3f && std::fabs(right) < 1e-3f) continue;
        if (!(valid_mask & (1u << i))) return false;
        const float r = float(rpm[i]) / rpm_ref;
        const float push = direction[i] * r * std::fabs(r);
        u_forward += fwd * push;
        u_right += right * push;
    }
    return true;
}

}  // namespace velocity_model
