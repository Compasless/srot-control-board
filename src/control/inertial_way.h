#pragma once
// =============================================================================
//  control/inertial_way — the hull's speed over the floor from everything on board, for the seconds the bottom camera gives none.
//
//  What the camera's absence costs is not the hull's physics but the water: eddies push it about by 4 cm/s2 every second or so, and no
//  thrust model feels them. The accelerometer does. Its own error is a wrong idea of level, and with the gyro's own level in place of the
//  BNO's (inertial_attitude.h, pulled) that error moves by 0.003 m/s2 in ten seconds and not by 0.03. An error that slow is learnt from
//  the camera while there is one. So this filter never stops: through holds, turns and legs, armed or not.
//
//  State, over north and east unless said: the speed; what the level is wrong by, as an acceleration; the accelerometer's bias and
//  the gyro's drift of the level, both fixed to the hull, so that a turn tells them from the level; the eddy that pushes now.
//  The accelerometer drives it. Two things correct it: a camera sample, at the instant it was taken, and what the thrust model
//  (velocity_model.h) says the hull should be gaining, which holds the speed by the drag. A model-aided inertial navigator, as Hegrenaes and
//  Hallingstad 2011 and Arnold and Medagoda 2018 have them; without their DVL.
//
//  Simulated, 96 lines it was not tuned on: 10 s without the camera end 6.3 cm off, 13.0 in 95 of 100 (arati_ws measured-bars 183).
//  Pure: <cmath> and <cstdint>, no clock. 1.4 kB: made on the heap once.
// =============================================================================
#include <cmath>
#include <cstdint>

namespace inertial_way {

struct Config {
    float level0 = 0.3f, bias0 = 0.05f, drift0 = 0.02f;     // 1 sigma at the start: m/s2, m/s2, m/s2 per s
    float level_walk = 3.5e-4f;       // m/s2 per root second: the gyro's noise, and what is not modelled
    float bias_walk = 1e-4f, drift_walk = 1e-5f;
    float accel_noise = 2e-3f;      // m/s2 per root hertz
    float eddy = 0.06f, eddy_s = 1.0f;      // m/s2 and how long one lasts
    float model_noise = 0.015f;      // m/s2, 1 sigma of what the thrust model says over a step, besides eddies
};

class Way {
public:
    static constexpr uint32_t STEP_US = 50000;      // the filter's own step; the speed runs on between by the accelerometer
    static constexpr uint32_t PAST_US = 10000;
    static constexpr int PAST = 48;                 // so far back a camera sample may be from: 0.47 s
    static constexpr float LEARNT_S = 15.0f;        // of camera before it is trusted

    void configure(const Config& c) { c_ = c; }
    void reset() { begun_ = false; seen_s_ = 0; }
    bool begun() const { return begun_; }
    // Trusted to carry the speed: it has watched the camera for so long.
    bool learnt() const { return begun_ && seen_s_ >= LEARNT_S; }

    // One control tick. `an`, `ae`: the level acceleration with gravity out, by the gyro's own level. `known`: the thrust model
    // speaks; `fx`, `fy` what it says the hull gains at the speed vx(), vy(), `dx`, `dy` how fast an error there dies, along its axes.
    void tick(uint64_t now, float an, float ae, float yaw, bool known, float fx, float fy, float dx, float dy) {
        if (!std::isfinite(an) || !std::isfinite(ae) || !std::isfinite(yaw)) { reset(); return; }
        if (!begun_) { begin(now); an_ = an; ae_ = ae; yaw_ = yaw; return; }
        const float dt = 1e-6f * float(now - last_);
        if (!(dt > 0)) return;
        if (dt > 0.1f) { reset(); return; }         // nothing was felt for so long: what it knew is of another place
        last_ = now;
        const float c = std::cos(yaw), s = std::sin(yaw);
        const float mn = 0.5f * (an + an_), me = 0.5f * (ae + ae_);
        an_ = an; ae_ = ae; yaw_ = yaw;
        c_now_ = c; s_now_ = s;
        x_[VN] += (mn - x_[LN] - (c * x_[BX] - s * x_[BY])) * dt;
        x_[VE] += (me - x_[LE] - (s * x_[BX] + c * x_[BY])) * dt;
        x_[LN] += (c * x_[GX] - s * x_[GY]) * dt;
        x_[LE] += (s * x_[GX] + c * x_[GY]) * dt;
        sum_an_ += mn * dt; sum_ae_ += me * dt; sum_c_ += c * dt; sum_s_ += s * dt; sum_t_ += dt;
        if (known) { sum_fn_ += (c * fx - s * fy) * dt; sum_fe_ += (s * fx + c * fy) * dt; known_t_ += dt; sum_dx_ += dx * dt; sum_dy_ += dy * dt; }
        if (now - past_us_[(head_ + PAST - 1) % PAST] >= PAST_US) remember(now);
        if (sum_t_ >= 1e-6f * STEP_US) step();
    }

    // The camera's speed along the hull's axes, at the instant it was taken. False: that instant is not remembered.
    bool camera(uint64_t taken, float vx, float vy, float var) {
        float n, e, yaw;
        if (!begun_ || !(var > 0) || !std::isfinite(vx) || !std::isfinite(vy) || taken <= seen_us_ || !then(taken, n, e, yaw)) return false;
        const float c = std::cos(yaw), s = std::sin(yaw), age = 1e-6f * float(last_ - taken);
        const float off[2] = {c * vx - s * vy - n, s * vx + c * vy - e};
        // The camera claims twice what it is off by; what counts is what the misses show (as velocity_model.h, relSigma).
        const float r = var * std::fmin(1.0f, std::fmax(0.15f, unit_));
        const uint64_t since = seen_us_ ? taken - seen_us_ : 0;
        if (since < 500000) seen_s_ += 1e-6f * since;
        seen_us_ = taken;
        for (int k = 0; k < 2; ++k) {
            // v then = v now - what was gained since; its error since is that of the level and the bias, `age` long
            float h[N] = {};
            h[VN + k] = 1; h[LN + k] = age;
            h[BX] = age * (k ? s_now_ : c_now_); h[BY] = age * (k ? c_now_ : -s_now_);
            float ph[N];
            const float S = through(h, ph) + r;
            // What an earlier axis of the same sample moved is seen by the second as well.
            const float miss = k ? off[1] - moved_e_ : off[0];
            unit_ += (miss * miss / (S - r + var) - unit_) / 128;
            const float before = x_[VE];
            if (!k) gained_n_ = gained_e_ = 0;
            take(ph, S, miss);
            if (!k) moved_e_ = x_[VE] - before;
        }
        // What was learnt of then holds for every moment since.
        for (int i = 0; i < count_; ++i) {
            const int j = (head_ + PAST - 1 - i) % PAST;
            if (past_us_[j] < taken) break;
            past_n_[j] += gained_n_; past_e_[j] += gained_e_;
        }
        gained_n_ = gained_e_ = 0;
        return true;
    }

    float north() const { return x_[VN]; }
    float east() const { return x_[VE]; }
    float vx() const { return c_now_ * x_[VN] + s_now_ * x_[VE]; }
    float vy() const { return c_now_ * x_[VE] - s_now_ * x_[VN]; }
    float sigma() const { return std::sqrt(std::fmax(0.0f, std::fmax(C_[VN][VN], C_[VE][VE]))); }
    // For looking at: what the level is wrong by now, m/s2.
    float level(bool east) const { return x_[east ? LE : LN]; }

private:
    enum { VN, VE, LN, LE, BX, BY, GX, GY, WN, WE, N };

    void begin(uint64_t now) {
        for (int i = 0; i < N; ++i) { x_[i] = 0; for (int j = 0; j < N; ++j) C_[i][j] = 0; }
        const float s0[N] = {0.5f, 0.5f, c_.level0, c_.level0, c_.bias0, c_.bias0, c_.drift0, c_.drift0, c_.eddy, c_.eddy};
        for (int i = 0; i < N; ++i) C_[i][i] = s0[i] * s0[i];
        begun_ = true; last_ = now; seen_us_ = 0; seen_s_ = 0; unit_ = 1;
        head_ = count_ = 0;
        clear();
        remember(now);
    }
    void clear() { sum_an_ = sum_ae_ = sum_c_ = sum_s_ = sum_t_ = sum_fn_ = sum_fe_ = known_t_ = sum_dx_ = sum_dy_ = 0; }
    void remember(uint64_t now) {
        past_us_[head_] = now; past_n_[head_] = x_[VN]; past_e_[head_] = x_[VE]; past_yaw_[head_] = yaw_;
        head_ = (head_ + 1) % PAST;
        if (count_ < PAST) ++count_;
    }
    bool then(uint64_t t, float& n, float& e, float& yaw) const {
        uint64_t later = last_;
        float ln = x_[VN], le = x_[VE], ly = yaw_;
        if (t > later) return false;
        for (int i = 0; i < count_; ++i) {
            const int j = (head_ + PAST - 1 - i) % PAST;
            if (past_us_[j] <= t) {
                const float span = float(later - past_us_[j]), w = span > 0 ? float(t - past_us_[j]) / span : 0;
                n = past_n_[j] + w * (ln - past_n_[j]); e = past_e_[j] + w * (le - past_e_[j]);
                yaw = past_yaw_[j] + w * std::remainder(ly - past_yaw_[j], 6.28318530718f);
                return true;
            }
            later = past_us_[j]; ln = past_n_[j]; le = past_e_[j]; ly = past_yaw_[j];
        }
        return false;
    }
    // C' = A C A^T for A = I with `by` added at (to, from): rows, then columns.
    void flow(int to, int from, float by) {
        for (int j = 0; j < N; ++j) C_[to][j] += by * C_[from][j];
        for (int j = 0; j < N; ++j) C_[j][to] += by * C_[j][from];
    }
    void step() {
        const float dt = sum_t_, c = sum_c_ / dt, s = sum_s_ / dt;
        flow(VN, LN, -dt); flow(VE, LE, -dt);
        flow(VN, BX, -c * dt); flow(VN, BY, s * dt); flow(VE, BX, -s * dt); flow(VE, BY, -c * dt);
        flow(LN, GX, c * dt); flow(LN, GY, -s * dt); flow(LE, GX, s * dt); flow(LE, GY, c * dt);
        const float fade = std::exp(-dt / c_.eddy_s);
        for (int k = WN; k <= WE; ++k) {
            x_[k] *= fade;
            for (int j = 0; j < N; ++j) { C_[k][j] *= fade; }
            for (int j = 0; j < N; ++j) { C_[j][k] *= fade; }
            C_[k][k] += c_.eddy * c_.eddy * (1 - fade * fade);
        }
        for (int k = 0; k < 2; ++k) {
            C_[VN + k][VN + k] += c_.accel_noise * c_.accel_noise * dt;
            C_[LN + k][LN + k] += c_.level_walk * c_.level_walk * dt;
            C_[BX + k][BX + k] += c_.bias_walk * c_.bias_walk * dt;
            C_[GX + k][GX + k] += c_.drift_walk * c_.drift_walk * dt;
        }
        if (known_t_ > 0.99f * dt) {
            // The accelerometer against the thrust model: level + bias + eddy, less what an error in the speed changes of the drag.
            const float dx = sum_dx_ / dt, dy = sum_dy_ / dt;
            const float nn = c * c * dx + s * s * dy, ee = s * s * dx + c * c * dy, ne = c * s * (dx - dy);
            for (int k = 0; k < 2; ++k) {
                float h[N] = {}, ph[N];
                h[VN] = k ? -ne : -nn; h[VE] = k ? -ee : -ne;
                h[LN + k] = 1; h[WN + k] = 1; h[BX] = k ? s : c; h[BY] = k ? c : -s;
                const float says = (k ? sum_ae_ - sum_fe_ : sum_an_ - sum_fn_) / dt;
                const float S = through(h, ph) + c_.model_noise * c_.model_noise;
                // Not the speed's own term: the model was asked at the speed held here.
                const float miss = says - x_[LN + k] - x_[WN + k] - h[BX] * x_[BX] - h[BY] * x_[BY];
                take(ph, S, miss);
            }
            gained_n_ = gained_e_ = 0;
        }
        clear();
    }
    float through(const float h[N], float ph[N]) const {
        float S = 0;
        for (int i = 0; i < N; ++i) {
            ph[i] = 0;
            for (int j = 0; j < N; ++j) if (h[j] != 0) ph[i] += C_[i][j] * h[j];
        }
        for (int i = 0; i < N; ++i) S += h[i] * ph[i];
        return S;
    }
    void take(const float ph[N], float S, float miss) {
        const float n = x_[VN], e = x_[VE];
        for (int i = 0; i < N; ++i) x_[i] += ph[i] * miss / S;
        for (int i = 0; i < N; ++i) for (int j = 0; j < N; ++j) C_[i][j] -= ph[i] * ph[j] / S;
        for (int i = 0; i < N; ++i) if (!std::isfinite(x_[i]) || !(C_[i][i] >= 0)) { if (!(C_[i][i] > -1e-6f) || !std::isfinite(x_[i])) { reset(); return; } C_[i][i] = 0; }
        gained_n_ += x_[VN] - n; gained_e_ += x_[VE] - e;
    }

    Config c_;
    bool begun_ = false;
    uint64_t last_ = 0, seen_us_ = 0;
    float seen_s_ = 0, unit_ = 1, moved_e_ = 0, gained_n_ = 0, gained_e_ = 0;
    float an_ = 0, ae_ = 0, yaw_ = 0, c_now_ = 1, s_now_ = 0;
    float x_[N] = {}, C_[N][N] = {};
    float sum_an_ = 0, sum_ae_ = 0, sum_c_ = 0, sum_s_ = 0, sum_t_ = 0, sum_fn_ = 0, sum_fe_ = 0, known_t_ = 0, sum_dx_ = 0, sum_dy_ = 0;
    uint64_t past_us_[PAST] = {};
    float past_n_[PAST] = {}, past_e_[PAST] = {}, past_yaw_[PAST] = {};
    int head_ = 0, count_ = 0;
};

}  // namespace inertial_way
