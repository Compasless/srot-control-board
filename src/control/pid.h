#pragma once

// =============================================================================
//  control/pid — reusable PID with conditional integration (anti-windup),
//  filtered derivative-on-measurement, and output clamping.
//
//  Three properties worth knowing about, because each one was a real defect:
//
//  1. ANTI-WINDUP. The integrator is clamped to +/-imax, but that alone does not
//     stop windup: while the OUTPUT sits pinned at +/-outmax, integrating further
//     cannot possibly help — the extra charge only has to be paid back later as
//     overshoot. The mixer scales every thruster down uniformly on saturation, so
//     saturation is common here, not exotic. We therefore integrate only when the
//     output is inside its limits, or when the error would drive it back toward
//     the linear region (ArduPilot AC_PID does the same thing).
//     The mixer's scale-down is a second limit, on the sum of the axes that share
//     thrusters, which this controller's own clamp cannot see: setAuthority().
//
//  2. FILTERED DERIVATIVE. A raw (meas - prev)/dt at 500 Hz multiplies gyro noise
//     by 500. Unfiltered D is why D could not be raised during tuning: the term is
//     mostly noise, so it buzzes the motors long before it damps anything. A
//     one-pole low-pass at PID_D_FILT_HZ makes D usable. Cutoff is compile-time on
//     purpose — see config.h.
//
//  3. NaN CONTAINMENT. constrain(NaN, lo, hi) returns NaN, so a single non-finite
//     sample used to poison the integrator PERMANENTLY (every later constrain()
//     passed the NaN straight through) and there was no way back except reset().
//     Attitude and gyro are guarded upstream; depth is not, so a bad Bar30 read
//     reached the depth PID directly. Non-finite inputs are now rejected and a
//     poisoned integrator self-heals.
// =============================================================================

#include <Arduino.h>
#include <math.h>
#include "config.h"      // PID_D_FILT_HZ

class PID {
public:
    void setGains(float kp, float ki, float kd) {
        _kp = kp; _ki = ki; _kd = kd;
        if (!(ki > 0.0f)) _integ = 0.0f;
    }
    // IMAX bounds the integral contribution in normalized output units.
    void setLimits(float imax, float outmax) {
        _imax = max(0.0f, imax); _outmax = outmax;
        _integ = constrain(_integ, -_imax, _imax);
    }
    // Per-instance filter cutoffs, Hz. 0 disables that filter.
    //   fltd = DERIVATIVE filter, was the single compile-time PID_D_FILT_HZ for every axis.
    //          ArduSub runs 30 Hz on roll/pitch but only 5 Hz on yaw -- one global value
    //          cannot express that, and yaw is the axis with the least useful signal.
    //   fltt = TARGET filter (ArduSub FLTT). We had none: a stepped setpoint went straight
    //          into the proportional term, so every stick movement and every controller
    //          handover arrived as a step the thrusters had to answer instantly.
    void setFilters(float fltd_hz, float fltt_hz) { _fltd = fltd_hz; _fltt = fltt_hz; }

#ifdef SROT_ICM_CONTROL
    // SMAX in normalized torque/s, PDMX in normalized torque. Zero disables.
    void setFeedbackLimits(float slew, float maxPd) {
        if (slew != _feedbackSlew) {
            _feedbackSlew = slew;
            _positiveSlew = _negativeSlew = 0.0f;
            _feedbackReady = false;
        }
        _maxPd = maxPd;
    }
    float feedbackScale() const { return _feedbackScale; }
#endif

    // How much of this controller's last output the thrust allocation delivered:
    // 1 = all of it, 0.667 = a third was scaled away. The allocation saturates on
    // the SUM of the axes that share its thrusters, so an output well inside
    // +/-outmax can still be cut, and the clamp test below cannot see that. While
    // the axis is being cut, the integrator may fall but not grow: the effort it
    // would add is not reaching the water, and it would all arrive at once when
    // the other axis lets go. One tick late by construction (the mix follows the
    // controllers), which at 500 Hz is 2 ms.
    void setAuthority(float delivered) {
        _authority = isfinite(delivered) ? constrain(delivered, 0.0f, 1.0f) : 1.0f;
        _limitedDirection = 0;
        _allocationUnavailable = false;
    }
    void setDirectionalAuthority(float delivered, float requested) {
        setAuthority(delivered);
        _allocationUnavailable = _authority == 0.0f;
        if (_authority < AUTHORITY_CUT && isfinite(requested)) {
            _limitedDirection = (requested > 0.0f) - (requested < 0.0f);
        }
    }
    // Below this the axis counts as cut. Not 1.0: a scale of 0.999 is arithmetic.
    static constexpr float AUTHORITY_CUT = 0.98f;

    // Advance measurement-side state without stepping the target or integrator.
    // With sensor timestamps, a duplicate or older observation has no effect.
    void observeMeasurement(float measurement, float dt, uint32_t measurement_us) {
        if (!isfinite(measurement) || !isfinite(dt) || !(dt > 0.0f)) return;
        const uint32_t interval = measurement_us-_measurement_us;
        if (measurement_us && _measurement_us && int32_t(interval) <= 0) return;
        const bool continuous = _measurementReady && (!measurement_us ||
            (_measurement_us && interval <= ICM_GYRO_FRESHNESS_US));
        const float sample_dt = measurement_us && continuous ? interval*1e-6f : dt;
        const float d_raw = continuous ? -(measurement-_prev_meas)/sample_dt : 0;
        const float fc = _fltd >= 0.0f ? _fltd : (float)PID_D_FILT_HZ;
        if (continuous && fc > 0.0f) {
            const float rc = 1.0f / (2.0f * (float)M_PI * fc);
            const float a = sample_dt/(sample_dt+rc);
            _deriv += a*(d_raw-_deriv);
        } else {
            _deriv = d_raw;
        }
#ifdef SROT_ICM_CONTROL
        observeFeedback(-_kp * measurement + _kd * _deriv, sample_dt, continuous);
#endif
        _prev_meas = measurement;
        _measurement_us = measurement_us;
        _measurementReady = true;
    }

    void resetMeasurement() {
        _prev_meas = 0;
        _deriv = 0;
        _measurement_us = 0;
        _measurementReady = false;
#ifdef SROT_ICM_CONTROL
        _feedbackReady = false;
        _positiveSlew = _negativeSlew = 0.0f;
        _feedbackScale = 1.0f;
#endif
    }

    // Feedforward participates in output saturation and allocation anti-windup.
    // Derivative is taken on the measurement (no setpoint-kick).
    float update(float setpoint, float measurement, float dt, float feedforward = 0.0f,
                 uint32_t measurement_us = 0, float targetFeedforwardGain = 0.0f) {
        // A non-finite input contributes nothing and must not touch stored state.
        if (!isfinite(setpoint) || !isfinite(measurement) || !isfinite(dt) ||
            !(dt > 0.0f) || !isfinite(feedforward) || !isfinite(targetFeedforwardGain)) {
            return 0.0f;
        }
        // Self-heal if state was somehow poisoned (belt-and-braces with the check above).
        if (!isfinite(_integ)) _integ = 0.0f;
        if (!isfinite(_deriv)) _deriv = 0.0f;

        // --- target (setpoint) low-pass, ArduSub FLTT -------------------------
        if (_fltt > 0.0f) {
            const float rc_t = 1.0f / (2.0f * (float)M_PI * _fltt);
            const float a_t  = constrain(dt / (dt + rc_t), 0.0f, 1.0f);
            _sp_f = _first ? setpoint : (_sp_f + a_t * (setpoint - _sp_f));
        } else {
            _sp_f = setpoint;
        }
        setpoint = _sp_f;
        feedforward += targetFeedforwardGain * setpoint;

        const float err = setpoint - measurement;

        observeMeasurement(measurement, dt, measurement_us);
        _first = false;

        // --- conditional integration (anti-windup) ----------------------------
        // Predict the output WITHOUT adding to the integrator. If it is already
        // saturated and this error pushes further into the same rail, hold the
        // integrator; otherwise integrate normally.
        float proportional = _kp * err;
        float derivative = _kd * _deriv;
#ifdef SROT_ICM_CONTROL
        _feedbackScale = 1.0f;
        if (_feedbackSlew > 0.0f) {
            const float recurringSlew = fminf(_positiveSlew, _negativeSlew);
            if (recurringSlew > _feedbackSlew) {
                _feedbackScale = fmaxf(0.1f, _feedbackSlew / recurringSlew);
                // Suppress fast gyro-driven action while retaining the pilot
                // target and the slower torque used to follow it.
                derivative -= (1.0f - _feedbackScale) * (_lastFeedback - _slowFeedback);
            }
        }
        const float absPd = fabsf(proportional + derivative);
        if (_maxPd > 0.0f && absPd > _maxPd) {
            const float pdScale = _maxPd / absPd;
            proportional *= pdScale;
            derivative *= pdScale;
            _feedbackScale = fminf(_feedbackScale, pdScale);
        }
#endif
        const float out_unsat = proportional + _integ + derivative + feedforward;
        const bool  push_high = (out_unsat >=  _outmax) && (err > 0.0f);
        const bool  push_low  = (out_unsat <= -_outmax) && (err < 0.0f);
        // Legacy callers can only infer the direction from the present demand.
        const bool starved = !_limitedDirection && _authority < AUTHORITY_CUT && err * out_unsat > 0.0f;
        if (!push_high && !push_low && !starved && !_hold) {
            float next = constrain(_integ + _ki * err * dt, -_imax, _imax);
            // In the direction the previous allocation clipped, allow existing
            // opposite-sign integral to unwind as far as zero.
            if (_allocationUnavailable) {
                next = constrain(next, fminf(0.0f, _integ), fmaxf(0.0f, _integ));
            } else if ((_limitedDirection > 0 && next > _integ) ||
                       (_limitedDirection < 0 && next < _integ)) {
                const float limit = _integ * _limitedDirection < 0.0f ? 0.0f : _integ;
                next = _limitedDirection > 0 ? fminf(next, limit) : fmaxf(next, limit);
            }
            _integ = next;
        }

        const float out = proportional + _integ + derivative + feedforward;
        if (!isfinite(out)) { _integ = 0.0f; _deriv = 0.0f; return 0.0f; }
        return constrain(out, -_outmax, _outmax);
    }

    void reset() {
        _integ = 0; _first = true; _sp_f = 0;
        setAuthority(1.0f);
        resetMeasurement();
    }

    // Hold the integrator where it is (no integration) until released. The stored effort
    // stays in the output; P, D and feedforward run as normal.
    void holdIntegrator(bool hold) { _hold = hold; }
    bool integratorHeld() const { return _hold; }

    // Seat the integrator at a known effort, in normalized output units (bounded by
    // IMAX). The depth loop uses it to replace the charge spent breaking the surface
    // with the hull's learned hold trim once it is under (depth_control.cpp).
    void setIntegralOutput(float effort) {
        if (!isfinite(effort)) return;
        _integ = constrain(effort, -_imax, _imax);
    }

    // Retain the error*time diagnostic API while storing weighted output effort.
    float integral() const {
        const float raw = _ki > 0.0f ? _integ / _ki : 0.0f;
        return isfinite(raw) ? raw : 0.0f;
    }

    // Integral contribution in normalized output units, preserved across Ki changes.
    float integralOutput() const {
        return isfinite(_integ) ? _integ : 0.0f;
    }

    // Transfer only effort already held by the integrator. Return the signed
    // output actually removed, including rounding and the stop-at-zero bound.
    // Zero Ki has no output to transfer and must never be used as a divisor.
    float bleedIntegralOutput(float amount) {
        if (!isfinite(amount) || !isfinite(_ki) || _ki == 0.0f ||
            !isfinite(_integ)) return 0.0f;
        if (amount * _integ <= 0.0f) return 0.0f;
        const float before = _integ;
        if (_integ > 0.0f) _integ = max(0.0f, _integ - amount);
        else _integ = min(0.0f, _integ - amount);
        return before - _integ;
    }

    // Remove `amount` from the integrator, saturating at zero and never changing sign.
    // Used by the CoB auto-trim to actually HAND OVER steady effort to its feedforward
    // trim: it used to only add to the trim while leaving the integrator untouched, so
    // the same charge was transferred over and over and the trim ramped to its clamp.
    void bleedIntegral(float amount) {
        const float effort = fabsf(amount) * _ki;
        if (!isfinite(effort)) return;
        bleedIntegralOutput(copysignf(effort, _integ));
    }

private:
    bool _hold = false;
#ifdef SROT_ICM_CONTROL
    void observeFeedback(float feedback, float dt, bool continuous) {
        if (!(_feedbackSlew > 0.0f)) return;
        if (!continuous || !_feedbackReady || !isfinite(feedback)) {
            _positiveSlew = _negativeSlew = 0.0f;
            _slowFeedback = feedback;
        } else {
            // Preserve slow motion through the adaptive path. Match this
            // low-pass state to the actual gyro edge cadence.
            constexpr float motionRc = 1.0f / (2.0f * float(M_PI) * 8.0f);
            _slowFeedback += dt / (dt + motionRc) * (feedback - _slowFeedback);
            // Hold opposite-slope peaks over a short period. A one-way step
            // in feedback cannot activate gain reduction on its own.
            constexpr float decayTime = .14f;
            const float decay = decayTime / (decayTime + dt);
            const float slope = (feedback - _lastFeedback) / dt;
            _positiveSlew = fmaxf(slope, _positiveSlew * decay);
            _negativeSlew = fmaxf(-slope, _negativeSlew * decay);
        }
        _lastFeedback = feedback;
        _feedbackReady = isfinite(feedback);
    }

    float _feedbackSlew = 0.0f, _maxPd = 0.0f;
    float _lastFeedback = 0.0f, _slowFeedback = 0.0f, _positiveSlew = 0.0f, _negativeSlew = 0.0f;
    float _feedbackScale = 1.0f;
    bool _feedbackReady = false;
#endif
    float _kp = 0, _ki = 0, _kd = 0;
    float _imax = 1.0f, _outmax = 1.0f;
    float _integ = 0, _prev_meas = 0, _deriv = 0;
    uint32_t _measurement_us = 0;
    float _sp_f  = 0;              // filtered setpoint (FLTT)
    float _fltd  = -1.0f;          // <0 = use PID_D_FILT_HZ
    float _fltt  = 0.0f;           // 0 = target filter off
    bool  _first = true;
    bool  _measurementReady = false;
    float _authority = 1.0f;       // fraction of the last output the allocation delivered
    int8_t _limitedDirection = 0;  // sign of the previous curtailed body-axis demand
    bool _allocationUnavailable = false;
};
