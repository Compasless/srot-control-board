# SROT — Algorithms in Full Detail

The math and logic behind every control algorithm, step by step. This is the deep-dive
companion to `ARCHITECTURE.md` (which gives the big picture). Symbols: `ω` = body angular
rate (rad/s), `τ` = torque demand (normalized −1..1), `dt` = 0.002 s.

Contents: 1. Attitude estimation · 2. Cascade attitude control · 3. Yaw heading-hold ·
4. Depth control · 5. Model-based control (drag FF / cross-coupling / CoB trim) ·
6. Thrust allocation & shaping · 7. Motor-direction detect · 8. Relay auto-tune ·
9. Pico RPM closed loop · 10. Failsafes & arming.

---

## 1. Attitude estimation (`drivers/bno085.cpp`)

SROT does **not** run its own EKF. The BNO085 fuses accel + gyro internally (Kalman) and
outputs a unit quaternion `q = (qw, qx, qy, qz)` (GAME_ROTATION_VECTOR, mag off) at 400 Hz.

**INT-gated read:** the driver reads only while the BNO's INT line is asserted LOW (a full
SHTP packet is ready), with a 100 ms blind-poll safety net. This avoids reading mid-packet
(the cause of high-rate SHTP resets).

**Quaternion → Euler** (radians), with the `asinf` argument clamped so float rounding on a
near-unit quaternion can't produce NaN:
```
yaw   = atan2(2(qx·qy + qz·qw),  qx²−qy²−qz²+qw²)
s     = clamp(−2(qx·qz − qy·qw) / (qx²+qy²+qz²+qw²),  −1, +1)
pitch = asin(s)
roll  = atan2(2(qy·qz + qx·qw), −qx²−qy²+qz²+qw²)
```
Body rates `ω = (gx, gy, gz)` come straight from the calibrated gyro report (low latency —
this is what the rate loop uses). On a BNO reset the last-good attitude is held for 150 ms.

With `BNO_SWAP_ROLL_PITCH=1`, the relative game quaternion is normalized and
expressed in the gyro's body basis before Euler conversion. The proper rotation
maps `(x,y,z)` to `(y,x,-z)`. Quaternion conjugation by that mount rotation gives
`(w,y,x,-z)` and preserves the relative identity attitude. This supports body roll
beyond 90° and combined rotations. Invalid quaternions retain the last valid
attitude and do not refresh its sample timestamp. Level trims and the one-shot
yaw reference are applied downstream to the Euler angles.

### One-shot magnetic yaw reference (`control/yaw_ref.cpp`)

`GAME_ROTATION_VECTOR` is the **mag-free** fusion, chosen on purpose: inside a metal hull with
eight thrusters drawing tens of amps, a 9-DOF yaw jumps the instant you throttle up, because
motor current swamps the ~50 µT earth field. The price is a yaw with **no earth reference**.

`MAG_YAW_REF = 1` recovers the reference without ever putting the mag in the loop. Once, at
boot, disarmed and still, over ≥100 samples spanning ≥1 s:

```
# 1. hard/soft iron cal (from CAL_MAG_*)
c = (m − mag_offset) ⊙ mag_scale
# 2. reject implausible fields — 25..65 µT is the whole earth's surface
if |c| ∉ [25, 65] µT: refuse
# 3. TILT-COMPENSATE using the (mag-free, trustworthy) roll/pitch.
#    atan2(my, mx) alone is valid only dead level: a few degrees of bow-down
#    injects an error the same size as the one we are correcting.
Xh = cx·cos(p) + cy·sin(r)·sin(p) − cz·cos(r)·sin(p)
Yh = cy·cos(r) + cz·sin(r)
heading = atan2(−Yh, Xh)
# 4. circular mean of (heading − game_yaw), + declination
offset = wrapPi(atan2(Σ sin Δ, Σ cos Δ) + MAG_DECL)
```

Headings are averaged as **unit vectors, not angles** — a naive mean of samples either side of
±π lands 180° wrong. The same resultant length `R = |Σ(sin,cos)| / n` doubles as the stability
gate (`R < cos(8°)` → refuse); `max − min` would be wrong across the wrap.

`Task_SensorRead` then publishes `yaw = wrapPi(game_yaw + offset)` at the **single** point where
yaw is written, so heading-hold, absolute `TURN`, `ATTITUDE` and `VFR_HUD` cannot disagree.

**Fails safe.** Low mag accuracy, bad field magnitude or unstable samples all refuse, leaving
`offset = 0` — i.e. exactly the pre-existing relative-yaw behaviour. Refusals are sticky (a
retry loop would flap the reported heading); `MAG_ALIGN = 1` re-tries explicitly, and is refused
while armed because dropping the offset mid-dive would step the heading-hold target.

**What it does not fix:** drift. The 6-axis yaw still creeps ~0.5–3 °/min, so a long dive loses
absolute accuracy. Correcting that needs a continuous mag correction — reintroducing exactly the
motor sensitivity this design avoids. Enabling `BNO_USE_MAG` turns the mag *report* on but never
adds the mag to the fusion.

---

## 2. Cascade attitude control (`control/attitude_control.cpp`, `control/pid.h`)

### ICM-control commissioning profile

The ICM driver applies TDK's I2C interface settings before starting the
gyroscope. It disables I3C SDR, DDR and in-band interrupts, sets I2C slew
rate, verifies the changed fields, and returns to register bank 0.
[ICM-42605 datasheet, section 12.3](https://www.mouser.com/pdfDocs/DS-ICM-42605v1-2.pdf#page=54)

The ICM driver reads six axes in one burst against the latest data-ready
edge. It rejects a read if a new edge arrives during the transaction and
counts edges skipped before the next accepted sample. A transfer deferred
before sending a command can retry on another service tick while the same
edge is less than 4 ms old. After an on-wire failure, acquisition waits for
the next edge. The driver requests
reinitialization after 100 ms with neither accepted samples nor data-ready
edges, and only after a successful ICM status read. It leaves the interrupt
attached during a shared bus outage so acquisition can resume on the next
successful read. A data-ready interrupt wakes the dedicated reader between
individual BNO085 and Bar30 transactions. It also wakes after a 1 ms
timeout to handle retries and recovery.
ESP-IDF serializes transfers on the shared I²C port. BNO reads have an
8 ms minimum transfer budget to accommodate long SHTP chunks. The Bar30
shares that 8 ms: at 4 ms, waiting behind the ICM for the port used up its
budget, so the driver skipped about 43 Bar30 transfers a minute at rest, and
runs of those failures withdrew depth. The ICM
keeps its own 4 ms transaction budget. The slower BNO task
publishes its reference with the original receipt timestamp before any
synchronous calibration save.
On the commissioning board, direct reads delivered more fresh samples
than the FIFO reader under mixed sensor traffic.
The stock ESP-IDF 4.4.7 I2C driver can wait one second for a lost
completion interrupt despite a short Wire timeout. The ICM profiles
build a checksum-pinned backport that limits each completion wait to
the remaining transfer budget. On the 400 kHz navigation bus it reserves
nominal wire time plus one RTOS tick before taking the port mutex. It skips
the transfer if that time is no longer available after arbitration or bus
recovery. This avoids aborting a transaction immediately after putting it
on the wire. With an unresponsive ICM on the bench,
the worst observed BNO poll fell from 1.71 s to 16.2 ms. A poll can use
multiple transfers, and a stuck electrical bus can still interrupt
gyro acquisition. The logging profile is disarmed-only. Qualify on-board
timing and measure the mount before enabling active control.
[Espressif timeout fix](https://github.com/espressif/esp-idf/commit/976b847ca17a162c0a6060b81c7943b3a2b73e20)

The commissioning controller allows the BNO085 to finish its initial
exchange before enabling ICM sampling on I2C0. It starts raw acquisition
after up to 12 seconds even if the BNO tilt is unavailable.

The observer estimates gyro bias from 200 ICM samples with a confirmed
disarmed state. A fresh, agreeing BNO tilt starts collection and must be
present when seeding the quaternion. Each gyro sample must be below
0.10 rad/s. Over the window the mean rate and RMS residual must each stay
at or below 0.045 rad/s, and the independent BNO attitude must remain
within about 1.15 degrees of its starting orientation. The window tests
admit bounded vibration and reject slow hull rotation during bias seeding.
A missed arming snapshot pauses collection without using the unverified
sample. After 20 ms without confirmed disarm, the observer clears the seed.
Arming, disagreement, 100 ms without tilt agreement, motion, or an ICM
discontinuity also clears it.

A hull held in the water never gives that still second. There the observer integrates
the gyro from the BNO attitude over 2.5 s; the turn the BNO did not see, divided by the
time, is the bias. It is accepted, as the mean of two windows in a row, when they agree
within 0.006 rad/s and each is at most 0.045 rad/s. The hull must be disarmed throughout
and turn slower than 0.6 rad/s. A still hull is seeded by the still second first.

When the heading reference locks while disarmed, the attitude, its history and its bias
turn with the new north under a new generation. Only a change of the level trim drops
the estimate.
Each new ICM sample propagates the estimate using the edge-to-edge interval.
In both ICM profiles the BNO rotation and gyro report rates are 100 Hz to
share the bus. The I2C SH-2 library lacks host-clock capture timestamps, so
the observer uses the newest BNO report received by the time of each ICM
edge. It retains the preceding BNO report when a newer one arrives while
the ICM register read is completing. A reset or missing reference clears
both reports. The observer compares BNO tilt to recent ICM quaternion
history. BNO tilt corrections are gated by specific force and angular motion
and act only about the world tilt axes. A gyro gap over 20 ms, sample age of
20 ms, or clipping invalidates the estimate.

After 500 ms without an accepted BNO tilt update, the controller reports
holdover. Fresh gyro propagation retains the three-second grace period.
Beyond that, continued control requires at least 500 ms of low angular rate,
stable ICM specific force near gravity, agreement with the predicted down
direction, and zero-thrust propulsion commands. Armed idle that spins the
thrusters does not qualify. Holdover ends after eight seconds without an
accepted BNO tilt update, or earlier if the quiet conditions fail after the
initial grace period. The accelerometer can correct only tilt, with a total
correction budget of 1.5 degrees per outage because steady translation can
imitate gravity. During holdover, arming is refused and linear acceleration is
withdrawn from measured DIST. The distance estimator can still use fresh camera
velocity with usable attitude, subject to its existing uncertainty limits.
An accepted BNO tilt update resumes normal feedback from a live estimate.
Recovery from an invalid estimate requires a disarmed reseed. Existing automatic manoeuvre
safety monitoring disarms on invalid ICM attitude with a STATUSTEXT reason.
Other stabilized paths withdraw attitude torque immediately and retain the
existing depth and MANUAL paths.

The outer loop computes body-frame tilt error before admitting heading
correction. Large tilt reduces heading correction. The ICM build exposes
`ATC_ACC_R_MAX`, `ATC_ACC_P_MAX`, and `ATC_ACC_Y_MAX` in degrees/s².
Each accepts 10–720 and defaults to 171.88734 degrees/s² (3 rad/s²).
They set the stopping-speed calculation and the body-rate slew limits in
STABILIZE, ACRO, DEPTH_HOLD, AUTO steering, SURFACE, and quaternion turns.
For a single-axis attitude error, the rate request is proportional near
the target and follows a square-root braking curve farther out. The
transition at angle `accel / gain²` matches the rate and its slope so
the requested rate can decrease within the configured acceleration when
the vehicle tracks it. This changes larger-angle braking with existing
tuning and preserves the near-target angle gain.
The controller applies one fraction to each rate-vector change, bounded
by the slowest requested axis, so a yaw-only command ramps about local
down even when the vehicle is tilted. The existing rate PID retains gains
and allocator anti-windup. The derivative and feedback slew monitor
advance on each fresh gyro edge using its measurement interval. If a late
tick receives several edges, it advances measurement-side filters in
order and computes the target, integral and output once using the newest
estimate. A sensor or filter source restart clears derivative and slew
history while retaining the existing mode and reset rules. Requalify the
tune under load when changing the acceleration limits.

Pilot yaw and AUTO yaw-rate commands rotate about local down in body
coordinates. Tilt feedback is perpendicular to local down. On yaw
release the shaped heading rate brakes to zero before capturing a new
bearing. Capture waits for 120 ms of low measured and commanded heading
rates from fresh samples. The 1.25 s fallback can capture while measured
motion persists once the commanded heading rate has braked below the
threshold and heading remains observable. Explicit mission heading locks
take effect immediately.
AUTO TURN completion also checks angular rate about local down.

Armed handoffs among STABILIZE, ACRO, DEPTH_HOLD and ordinary AUTO preserve
the shaped rate, PID state, and roll/pitch trim when the previous tick
published a valid flight-control output. Motor overrides, tune modes,
STYLE spins, recovery, and invalid feedback exclude this handoff path.
The depth controller and depth trim reset on entry unless the existing
AUTO-to-DEPTH_HOLD continuity rule applies.

`STUNT`, AUTO `STYLE`, and the `PATTERN` yaw turn use the same shaped
rate PIDs. Roll and pitch spins capture the requested body axis in the local
world frame at entry. Yaw spins align to local down. A quaternion direction
error corrects the passive axes through inversion. Signed rotation is
integrated from successive raw ICM samples projected onto that fixed axis.
Repeated control ticks on the same sample add no travel, and a gyro gap
terminates the turn. The demand slows with the remaining angle and can
correct an overshoot at up to 0.35 rad/s. Handoff requires travel within
one degree of the target, alignment within five degrees, and 150 ms
with measured and commanded rates at or below 0.1 rad/s. PATTERN heading
and level holds after the turn use the quaternion attitude path.

Once a loaded spectrum correlates with particular ESC evidence, the local
control build can specify up to four distinct motor and harmonic pairs
with `SROT_ICM_NOTCH_SOURCES`. For example, PlatformIO accepts
`-D SROT_ICM_NOTCH_SOURCES={5,2},{6,1}`. Motor numbers are 1–8 and harmonic
orders are 1–5. The single-source `SROT_ICM_NOTCH_MOTOR` and
`SROT_ICM_NOTCH_ORDER` flags are also supported. A build with neither
selection runs without RPM filtering.

Each requested centre is order × mechanical RPM ÷ 60. The filter accepts
RPM from active, driven ESCs and rejects startup, reversal, faults and
evidence 50 ms old. The age includes time on the Pico, serial transit and
time since receipt. Each trapezoidal notch uses the measured gyro interval
and has a slewed centre within 8–70 Hz. The single-source Q is 3. A bank
uses narrower Q=5 sections to limit added phase lag. Nearby requests
share the first section in build-list order, with hysteresis at the
overlap boundary. A section fades out when its RPM expires or its centre
falls behind the requested frequency. A section uses gyro intervals from
1.5 to 12 ms and restarts if its centre reaches 94% of the current
interval's Nyquist frequency. This lets lower harmonics remain active
through a short missed slot while a higher harmonic bypasses that edge.
Longer gaps, disarming, estimator resets and Pico evidence resets clear
the filter state. The control task advances the notch on up to four
fresh gyro edges after a late tick, before each edge updates measurement
feedback. Filtered rates feed the shared rate PIDs. Attitude propagation,
the safety monitor, manoeuvre tracking and
autotune use the original rates.
Pico converts electrical speed to mechanical RPM using seven pole pairs.
Confirm this matches the installed motor before correlating gyro frequencies.

Use `SROT_ICM_VIBRATION_LOG` and analyze the SD or direct USB capture with
`python tools/icm_vibration.py icmNNN.bin` (NumPy required). The report
looks for peaks in 1-second windows where exactly one motor was driven,
RPM stayed fresh, and the gyro record was continuous. A candidate must
track the predicted frequency across several speed plateaus. The report
also shows gaps and missing records. Confirm each candidate under normal
combined thrust and check phase lag near the control bandwidth before
selecting the build flags.

Run `python tools/icm_vibration.py icmNNN.bin --tracking` on a SROTICM2–4
capture to see rate error by mode and axis. The report includes the
commanded RMS rate, RMS and 95th percentile tracking error, counts of
allocator-limited samples, and RMS error during samples with full
allocator authority. Compare runs over equivalent manoeuvres, command
amplitudes and loads.

Use `python tools/icm_vibration.py capture.bin --filter-response` on a
SROTICM4 capture with the RPM notch selected under load. It compares paired
gyro input and output over two-second windows using the observed sample
times. Each window requires at least 95% sample coverage and no interval
over 12.5 ms. A window needs the same fully tracking sections throughout.
Bypass, fade, section changes, sequence gaps, and mode changes invalidate
the window. The report counts usable windows for each section mask. Older
SROTICM3 logs record whether the firmware selected the filter path and
cannot establish which sections contributed. The report shows
output/input power in dB over the 1–7 Hz motion band and the 8–70 Hz
vibration band. At the strongest input frequency in each band it reports
phase only when at least three windows provide coherent evidence. A
negative phase indicates output lag at that frequency. The report also
matches timestamps to raw acquisition records to expose gyro edges with
no filter record. This count can include invalid control estimates or
an edge that the controller never observed. Use matched runs
with deliberate excitation in the motion band to evaluate delay and the
individual ESC harmonic report to decide which vibration peaks to target.

In the ICM rate controller, rate feedforward uses the same shaped and
target-filtered command as feedback. Existing feedforward gains keep their
units and steady-state gain. Derivative feedback still follows gyro
sample timestamps and does not react directly to a target step.

ICM builds expose per-axis `ATC_RAT_{RLL,PIT,YAW}_SMAX` and `_PDMX`.
SMAX is the slew threshold in normalized torque per second. It tracks
positive and negative peaks in measurement-driven P+D using the original
gyro timestamps. A target step alone cannot activate it. When both slew
directions exceed the threshold, gain falls on the part of feedback above
an 8 Hz low-pass baseline, with a 10% minimum gain for that component.
The low-frequency feedback, command, integral and feedforward retain their
usual paths. PDMX caps the combined P+D term in normalized torque. Both
limits are applied before integration checks and final output clamping.
An expired gyro interval clears the slew history. The normal mode,
arming, and output gates retain priority over the controller.

ICM defaults enable SMAX at 4 normalized torque/s and PDMX at 1 normalized
torque. They are initial settings measured in a timestamped replay. Loaded
data is still required to tune them to this hull. Zero disables either
control manually. `PD_RLL`, `PD_PIT`, and `PD_YAW` show the lower of
the adaptive gain and P+D cap factor when that axis has a fresh active
output. An unavailable measurement is reported as NaN.

### Standard profile

Two nested loops per axis. **Outer (angle) loop** turns an angle error into a desired rate;
**inner (rate) loop** turns a rate error into a torque.

**Outer, roll & pitch:**
```
target_angle = expo(stick) · MAX_LEAN_RAD          # ≈ ±34°, PILOT_EXPO applied
desired_rate = (target_angle − measured_angle) · ATC_ANG_*_P
```
Yaw is handled separately (§3).

**Inner rate PID** (`pid.h`) — the workhorse. For each axis:
```
err    = desired_rate − ω
I     += Ki · err · dt ;   I = clamp(I, −IMAX, +IMAX)     # normalized output units
D      = −(ω − ω_prev) / dt                                # derivative ON MEASUREMENT
out    = Kp·err + I + Kd·D + rate_feedforward
τ      = clamp(out, −1, +1)
```
Key choices: **derivative-on-measurement** (not on error) → no "derivative kick" when the
setpoint steps; **integrator clamp** (anti-windup) so `I` can't run away at saturation;
**output clamp** to the normalized torque range. `dt` is a fixed 0.002 s.

**Rate feedforward** adds a lead proportional to the *commanded* rate:
```
τ = PID(desired_rate, ω, feedforward = ATC_RAT_*_FF · desired_rate)
```

Rate feedforward participates in the PID's saturation and allocation-authority
anti-windup checks. A saturated feedforward demand holds integration that would
push further into the limit, while opposing error can unwind it. Non-finite
feedforward or dt returns zero without updating controller state.

**Stick expo** (fine centre resolution, full authority at the ends):
```
expo(x) = (1−e)·x + e·x³        # e = PILOT_EXPO ∈ [0,1]
```

---

## 3. Yaw heading-hold (`attitude_control.cpp` `stabilize()`)

Yaw has two behaviours selected by the stick, with the max rate set by `PILOT_YAW_RATE`
(deg/s → rad/s):

```
yaw_stick = expo(stick_yaw)
if |yaw_stick| > 0.02:                     # active → fine RATE command
    desired_yaw_rate = yaw_stick · max_yaw_rate
    yaw_target = measured_yaw ;  hold = true
else:                                       # centred → HEADING-HOLD
    if capture_pending: yaw_target = measured_yaw; hold = true; capture_pending = false
    err = wrapPi(yaw_target − measured_yaw)                 # wrapped to [−π, π]
    desired_yaw_rate = clamp(err · ATC_ANG_YAW_P, ±max_yaw_rate)
```
On mode entry — and on the **disarmed→armed edge** — `reset()` sets `capture_pending = true`,
so the heading is captured on the **first centred cycle** (hold engages immediately, not only
after the first nudge). `wrapPi` guards NaN (a NaN would spin its `while` loop → watchdog).

### Explicit locks — `holdYaw(yaw_rad)`

Relying on "whatever the loop last latched" is correct in practice but guarantees nothing, so
AUTO sets the target outright:

```
holdYaw(y):  yaw_target = wrapPi(y);  hold = true;  capture_pending = false
```

`movement` raises a one-shot `Demand.yaw_lock` and the control loop forwards it:

- **Every translate leg** (`FWD`/`BACK`/`LEFT`/`RIGHT`, plus `HOLD`/`STOP`/`DIVE`) locks the
  heading it started with, held through cruise *and* braking.
- **A completed `TURN`** locks `s_target_yaw` — the heading it was *commanded* to reach.
  Previously the hold inherited `measured_yaw` at the moment the ±0.03 rad (~1.7°) completion
  test passed, so `TURN 90°` settled anywhere in 88.3–91.7° and then held that error; across a
  sequence of turns it compounded.
- **`ARC` is excluded** — it commands a yaw rate by design.

A yaw stick or `TURN` always overrides the lock (the `|yaw_stick| > 0.02` branch re-latches
every cycle), so the pilot still wins.

### Yaw reference — relative by default

The held heading is only as absolute as the yaw feeding it, and `GAME_ROTATION_VECTOR` yaw is
**relative**: an arbitrary zero that drifts ~0.5–3 °/min. Heading *hold* does not care (it
tracks a target in the same drifting frame, and drift over a 5 s leg is negligible), but
absolute `TURN` and run-to-run repeatability do. `MAG_YAW_REF` fixes the reference with a
one-shot magnetic alignment — see §1 and PARAMETERS.md.

---

## 4. Depth control (`control/depth_control.cpp`)

A single PID drives the vertical (heave) demand. The throttle stick commands a change
to the depth target:
```
if |stick| > 0.05:  target −= stick · MAX_CLIMB_MS · dt ;  target = max(target, 0)
heave = clamp(PI(−target, −measured_depth, dt) + DEPTH_D · filtered_downward_rate, ±1)
```
Entering DEPTH_HOLD latches `target = current_depth`.
The depth integral's heave ceiling is `DEPTH_I` times 1 m·s of accumulated
depth error, capped at full heave. The default gain therefore permits 0.1
normalized integral effort. This restores the limit used by the earlier
depth tune while keeping the integral state in output units.

The Bar30 health gate evaluates eight consecutive pressure samples. If the
raw excursion exceeds `BARO_JIT_MAX`, it tests the residual after subtracting
the median adjacent-sample trend, with a maximum allowance equivalent to
0.25 m/s in fresh water. A single step larger than the threshold or a sample
interval over 150 ms removes the trend allowance. The pressure, depth and
raw `BARO_P2P` diagnostic retain their original values.

Pressure damping uses two consecutive Bar30 samples timed at the midpoint
of their pressure conversions. The temperature conversion compensates the
pressure result, and its completion time can vary independently. The depth
loop low-passes downward rate with a 0.12 s time constant and holds
that rate between samples. At 150 ms without a fresh sample, damping goes
to zero and recovery starts with a fresh baseline. The existing full-depth
health gate still controls whether the mode can run. The damping term
participates in the PID's saturation and anti-windup. `DEPTH_D` retains its
units. The [depth defaults](PARAMETERS.md#depth-hold-real-depth-loop) use
sample-timed damping and still need confirmation in water.

The ICM control profile adds a transient correction to the pressure rate.
The control task rotates gravity-compensated ICM acceleration into earth
down using the attitude from the same sample. The correction advances
once per ICM timestamp while the BNO tilt reference is valid. A low-pass
filters acceleration, slow bias adaptation uses quiet vertical motion,
and the correction is limited to 0.17 m/s. The correction fades if the
inertial sample becomes stale or the BNO reference enters holdover.
A stale or invalid pressure rate clears the correction and withdraws
damping. Depth error, mode health, and the failsafe ascent continue to use
the existing pressure-based path.

### The sign convention, spelled out

Get this backwards and the vehicle dives when told to surface, so it is worth being explicit.
Two facts, from `docs/THRUSTER_MAP.md`:

- **Depth is positive DOWN** (metres below the surface).
- **Heave is positive UP** — `throttle +1` maps to `−1` on M5–M8, and a *positive* command on
  those motors pushes the vehicle *down*. Two negatives: positive throttle ascends.

Error and output therefore live in **opposite frames**, which is the trap. The PID is fed
**altitude** (`−depth`) so that error, output, integrator and derivative all share one frame.
Worked through, with the subject stated explicitly each time — this is where the original slip
happened, so no shorthand:

```
err = setpoint − measurement = (−target) − (−measured) = measured − target

measured deeper than target (measured > target):  err > 0 → heave > 0 → ASCEND  ✔ back toward target
measured shallower than target (measured < target): err < 0 → heave < 0 → DESCEND ✔ back toward target
SURFACE failsafe (target = 0, measured = 3 m):    err = +3 → heave > 0 → ASCEND  ✔
```

> This was **inverted** until 2026-07-30: the loop ran `PID(target, measured_depth)`, so a
> target deeper than the current depth produced a *positive* error and hence an *ascend*
> command. `DEPTH_HOLD` was divergent rather than mistuned, and — much worse — the SURFACE
> failsafe (leak / low battery / GCS loss, which sets target 0) drove the vehicle **down**.
> It survived because the Bar30 had not been fitted, so the loop had never run closed. See
> `AUDIT.md` R1.
>
> Negating the *inputs* rather than the output is a readability choice, not a correctness one —
> for this PID the two are provably identical from zero state. Altitude is preferred so that
> error, output, integrator and derivative share one frame, which is precisely the confusion
> that caused the bug.

---

## 5. Model-based control

The attitude controller supplies drag and cross-coupling torque as rate-PID
feedforward. Centre-of-buoyancy trim is applied to the mode's torque and heave
demands before the mixer. Model gains default to zero.

### 5.1 Angular drag feedforward (the `D(ν)ν` nonlinear damping)
The model estimates angular drag at the commanded body rate, including the
ICM profile's acceleration limit. The rate PID combines this torque with
its feedback before checking saturation and allowing integral growth.
```
roll  += ATC_DRAG_RLL · roll_rate_cmd·|roll_rate_cmd|
pitch += ATC_DRAG_PIT · pitch_rate_cmd·|pitch_rate_cmd|
yaw   += ATC_DRAG_YAW · yaw_rate_cmd·|yaw_rate_cmd|
```
A stationary rate command supplies zero model torque even during a measured
rotation, leaving natural damping available. `ATC_RAT_*_FF` already supplies
the linear rate feedforward term. Existing nonzero model gains keep their
units and need retuning against commanded rates in water.

### 5.2 Cross-coupling cancellation (the `C(ν)ν` Coriolis + off-diagonal terms)
A fast yaw induces roll/pitch through hydrodynamic coupling. Rather than wait for the gyro
to see the disturbance and the loop to react, the model uses the commanded body yaw rate:
```
roll  += XC_YAW2RLL · yaw_rate_cmd
pitch += XC_YAW2PIT · yaw_rate_cmd
```
These empirical gains are tuned from measured roll and pitch during yaw steps.
The single-axis autotune path bypasses both model terms to measure the plant.

### 5.3 Centre-of-Buoyancy auto-trim (the `g(η)` restoring term)
A shifted CoB/CG makes the sub sit with a constant tilt the attitude loop fights via a
steady rate-PID integrator. Bleed that steady integrator into a persistent feed-forward trim
so the integrator returns toward zero:
```
if angle-stabilized and TRIM_EN and sticks≈centre:      # "learn" gate
    requested = clamp(trim + TRIM_LEAK · I, ±TRIM_MAX) − trim
    moved = PID.remove_integral_output(requested)  # never past zero; zero Ki moves zero
    trim += moved
    current_PID_output −= moved                   # already computed before transfer
roll += trim_roll ; pitch += trim_pitch ; throttle += trim_thr
```
Apply this accounting independently to roll/pitch and, in depth modes, heave.
The stored total `I + trim` and the current cycle's effort are conserved, including
partial trim-clamp acceptance. Both terms use normalized output units. The legacy
`integral()` diagnostic API returns `I/Ki` when Ki is positive. Disabling `TRIM_EN`
freezes learning while retaining the learned trim until the existing mode/reset
boundary, avoiding a disable step.
As the trim grows, the angle error shrinks → `I` unwinds → the trim converges to hold the
bias with `I ≈ 0`. **Benefit:** full I-term headroom for real disturbances, no slow windup,
faster recovery, and a drifting trim value is a health signal. **Not a benefit:** it does
*not* save energy — the same thrust holds the sub level whether the number comes from `I` or
the trim; only physical ballast changes that. Learning freezes during large stick input and
resets on mode change (so a maneuver can't corrupt it). Finally all demands are clamped ±1.

---

## 6. Thrust allocation & shaping (`control/mixer.cpp`)

### 6.1 6-DOF allocation
For `FRAME_CLASS=4`, Arati's seven propeller action lines build a six-row
force/moment matrix. Body X is right, Y forward, Z up. Control roll maps to My,
pitch to Mx and right-yaw to negative Mz. M6/M7 share heave with M1/M4 while
providing roll. The allocator uses the inverse and one vertical null direction
for uniform saturation redistribution. Attitude-priority allocation is selectable.
Both policies return delivered authority for PID anti-windup. M8 is disabled.
The independently recorded CAD hub fixture checks the physical mapping and
mixed-demand regressions check the achieved wrench against every requested axis.

For `FRAME_CLASS=0`, the six body demands `[roll, pitch, yaw, throttle, forward, lateral]` map onto 8 thrusters
by a fixed **SUB_FRAME_VECTORED_6DOF** matrix `M` (row = motor, column = axis):
```
out[m] = Σ_axis  M[m][axis] · demand[axis]
```
M1-4 (horizontal) carry yaw/forward/lateral; M5-8 (vertical) carry heave/roll/pitch.

**Saturation** — normalize the horizontal and vertical groups independently. If a
group exceeds unit demand, scale all four outputs in that group by the same amount:
```
for group in [M1..M4, M5..M8]:
    s = max(1, max_m_in_group |out[m]|) ;   out[m] /= s
```
This preserves ratios inside each group. For both allocation paths, attitude
and depth receive their delivered fraction and the signed request before
`FRAME_REVERSE`. On the next tick the integral may grow in the direction
away from the last clip, subject to the PID output limits. Within the clipped
direction an opposite-sign integral may unwind as far as zero. An unactuated
or refused geometric axis reports zero authority, as do all axes during Pico
recovery or with an invalid motor-direction snapshot. With zero authority
the integral can only move toward zero. This feedback describes allocation
and firmware output permission. ESC RPM remains a separate observation.

### 6.2 Per-thruster shaping → DShot (`oneToDshot`)
Each normalized output becomes a 3D-DShot value through, in order:
```
n = clamp(out · dir, −1, 1)                 # dir = MOT_n_DIRECTION × detect sign
t = |n|
if t < 0.005:                               # centred → STOP (or MOT_SPIN_ARM idle)
    return NEUTRAL(1048)  (or forward idle at MOT_SPIN_ARM)
thr    = thstExpo(t, MOT_THST_EXPO)         # thrust-curve linearization (below)
shaped = MOT_SPIN_MIN + (1 − MOT_SPIN_MIN)·thr      # lift across the prop deadband
return  n≥0 ? 1049 + shaped·998            # forward band: 1049 (min) … 2047 (max)
            :   48 + shaped·999            # reverse band:   48 (min) … 1047 (max)
```
**Both DShot 3D bands run low→high *within themselves*** — the reverse band is NOT mirrored
about the 1048 neutral gap. Mapping it backwards (`1047 − shaped·999`, which this document
previously described) makes the *smallest* reverse demand ~full reverse and *full* demand a
dead stop: the motor judders from standstill and never spins up.

**Thrust linearization** — propeller thrust ∝ throttle² (`thrust = (1−e)·thr + e·thr²`), so
to make command→thrust linear we invert that quadratic (`thstExpo` solves it):
```
thstExpo(thrust, e) = ((e−1) + √((1−e)² + 4·e·thrust)) / (2e)      # e≥0.001; e→0 = linear
```
This is the same model as ArduPilot `MOT_THST_EXPO`. `MOT_SPIN_MIN` guarantees the smallest
command crosses the prop deadband instead of doing nothing then lurching. 1048 is the
3D-DShot neutral (zero thrust, ESC stays armed) — fixing the old "creep on arm" bug.

---

## 7. Motor-direction detect (`control/calibration.cpp`, mode 20)

For each thruster, a settle→thrust→detect state machine:
```
SETTLE:  hold all motors neutral; wait until gyro is quiet (|ω|² small) for 500 ms
THRUST:  pulse motor m at +0.30 for 200 ms
DETECT:  project each live gyro vector onto the expected angular factor for m;
         retain the signed peak and reject a weak or large cross-axis response
```
The expected response comes from `mixer::motorAngular(m)`, using the active
geometry's moments and control-axis signs for geometric frames. Frame 4 stores
learned directions in its own NVS bank. Its axial M5 has no geometric moment,
so gyro-only detection leaves axial direction unqualified.
If the measured sign matches, keep the existing detect correction; if opposite,
multiply that correction by −1. An inconclusive motor leaves its correction unchanged
and makes the overall result FAIL. The effective direction is
`MOT_n_DIRECTION × detect`, and it is baked into the **published `norm[]`** (in
`task_control_loop.cpp`) so it applies exactly once and reverses a thruster identically on the
raw DShot path **and** the Pico closed-loop RPM path (which derives its signed target from
`norm`). So the ArduSub-style setup reversal works on the Pico backend in both modes.
Run-correlated start, terminal status and the conclusive-motor mask are documented
in [`docs/MOTOR_DETECT_RESULTS.md`](docs/MOTOR_DETECT_RESULTS.md). Direction lists alone
are not a successful calibration result.

---

## 8. Relay auto-tune (`control/autotune.cpp`, Åström–Hägglund)

For each loop in turn (rate roll→pitch→yaw, angle roll→pitch→yaw, depth), apply a **relay**
(bang-bang) excitation: output `+A` when the error is negative, `−A` when positive. The
plant limit-cycles; measure the oscillation period `Tu` and amplitude `a`:
```
Ku = 4A / (π·a)                              # ultimate gain
Kp = 0.33·Ku                                 # conservative ("some overshoot") ZN
Ki = Kp / (0.5·Tu)
Kd = Kp · (Tu/3)
```
Excitation follows the same Schmitt-trigger state used to count measurement
crossings, so small zero-crossing noise retains the previous relay direction.
The tuner snapshots `ATUNE_AXES` at entry. Sum roll 1, pitch 2, yaw 4 and
depth 8. The default 15 selects all axes. An attitude axis includes its rate
and angle phases. Depth hold runs during selected attitude phases whenever
depth is available, even when its gains are excluded. A missing depth sensor
at entry excludes depth. A depth-only request then ends without excitation.

The tuner applies accepted gains live so the angle phase can use the tuned
rate loop. Depth D has a ceiling of 1.0 to admit the reset gain. A smaller
estimate is allowed. Each active term is also constrained to 0.25-4 times
its value at the start of the run. A zero term stays zero. For example, rate
P starting at 0.025 can finish between 0.00625 and 0.1. An invalid starting
gain or empty intersection with the absolute bounds rejects the phase
without changing any term. A bad measurement leaves the affected gains unchanged.
A failed rate skips its dependent angle. Other axes continue unless the
measured excursion exceeded its limit, which ends the run. On completion,
including partial completion, Core 0 receives one save request if any phase
passed. Zero passes produce no save. Operator cancellation, a safety abort or
loss of previously available depth during tuning restores the original gains.
Normal completion and failure both end with the outputs disabled.

On Arati the roll pair shares vertical authority with depth and pitch.
The relay calculation uses requested amplitude and does not compensate
for thrust saturation. The other axes receive rate damping during excitation.
The depth phase does not restore an absolute attitude. Check delivered
authority, cross-axis drift and depth hold in simulation before water tests.

---

## 9. Pico RPM closed loop (`src/pico/main.cpp`, Stage 2)

The Pico receives signed target RPM per motor. Its optional RPM loop combines
feedforward, PI, dynamic idle, slew limiting and a spin floor. Gains arrive in
the validated ESP32 `tl_cfg_t` snapshot. RPM_LOOP defaults to 0. The closed-loop
path requires physical loaded-motor qualification.
```
meas   = IIR-filter( signedRpm(eRPM/pole_pairs, dir) )       # RPM_FILT alpha
if |target| < RPM_MIN_TARGET:                                # centred stick
     target = RPM_IDLE (fwd)   if RPM_IDLE≥1  (Dynamic Idle: hold min rotation)
     else → neutral 1048, I=0  (stop)
err    = (target − meas) / RPM_MAX
I_candidate = clamp(I + RPM_KI · err · new_sample_interval_us / 500, ±1)
level  = RPM_FF_A·target        # feedforward (dominant, fast)
       + RPM_KP·err + I         # PI trims the residual
level  = spin_floor(slew_limit(clamp(level, ±1), RPM_SLEW))
DShot  = levelToDshot3D(clamp(level,−1,1))                   # 1048 neutral / bands
```
Only a new eRPM receipt can advance the integrator. The accepted increment is
limited to the portion allowed by the final saturation/slew/spin-floor output,
while increments that unwind a limit can proceed. Held samples and extended
telemetry leave the integral unchanged. After a 50 ms eRPM gap, PI state clears
and shaped feedforward remains active with TL_ST_WARNING. The first recovered
sample seeds the filter and interval without integrating the gap. Disarm,
neutral, raw mode, beacon and driver replacement clear PI state. Ki retains its
per-500 µs units. Dynamic idle supplies a positive idle target when configured.
Direction-dependent PI and learning also require fresh DIR_KNOWN evidence.
A command edge or 50 ms sample gap invalidates direction, and recovery requires
a low-speed receipt under a non-neutral command. Unknown RPM carries magnitude.

Fault detection distinguishes two cases from telemetry.

- **Present** (`TL_ST_PRESENT`): any valid telemetry within `PRESENT_TIMEOUT_MS` (500 ms).
  No telemetry ever → **not present** = "not detected" (ESC absent, or bidir DShot off) → the
  ESP32 reports `STATUSTEXT "Thruster N not detected"` (WARNING), **no** fault bit.
- **Fault**: present **and** commanded (`level ≠ neutral`) but `|meas| < RPM_FAULT_RPM` for
  `> RPM_FAULT_MS` → set the fault bit → ESP32 raises `"Thruster N fault"` (ERROR) + `ESC_STATUS`.

So a bare bench (no ESCs) reads "not detected", not "fault". Thrust estimation `T ≈ k_T·RPM²`
is plumbed for Phase 2a's model but not yet consumed. A one-shot **beacon beep** (`TL_FLAG_BEEP`,
disarmed only) chirps the ESCs once at power-up, never on arming.

---

## 10. Failsafes & arming (`tasks/task_control_loop.cpp`, `control/arming.cpp`)

Each cycle, unless already surfacing:
```
fs = enabled leak | sustained low fresh propulsion battery | enabled GCS loss
   | enabled companion loss during a companion-owned move or pilot control
if fs & armed:  mode ← SURFACE                 # controlled ascent to 0 m
```
**Arming:** `arming::canArm()` enforces pre-arm prerequisites (unless `ARMING_CHECK=0`). A
fresh thruster power cut always refuses arming. An UNKNOWN ESP-NOW kill state also refuses
ordinary arming. While armed, a cut or stale source cancels automatic procedures, resets the
controllers, and latches the final output gate until a disarmed state is observed and the
operator deliberately re-arms. This inhibit does not change the board's armed authority. **Motor
test** requires a ≥2 Hz keep-alive and auto-disarms on a >500 ms gap. When disarmed, every
thruster gets DShot 0 (stopped).

Revision 19 permits Bondor-only manual modes and motor testing after an earlier
companion session. Arm/disarm clears pilot ownership and old stick demands.
Pico protocol 2 requires fresh compatible identity and telemetry before arming.
Normal bidirectional operation requires every active-frame ESC, with no known
stall or pending neutral startup. The explicit bench override permits absent ESCs.

Pico loss, reboot or interrupted output cadence while armed selects latched
SURFACE after the safety-monitor gate. Old moves fail and motor routines abort.
The output task waits for a matching newly computed SURFACE acknowledgement,
fresh compatible link, normal output permission and 400 ms of neutral output.
Pico independently qualifies its actual output cadence, including disarmed time.
A 50 ms interruption restarts that qualification. Recovery neutral bypasses
MOT_SPIN_ARM. Kill inhibition and safety disarm take precedence. Paired Hengla
and Pico images are required. Physical recovery testing remains pending.

---

## 11. AUTO movement primitives (`control/movement.cpp`, mode 23)

One state machine offloads the companion's motion: it turns a high-level verb (forward / back /
strafe / turn / dive / arc / style / stop / hold) into thruster demands, with heading- and
depth-hold running around it in the control loop. Commanded over `MAV_CMD_SROT_MOVE` — see
`COMPANION_COMMS.md`.

### 11.1 Timer-based cruise — and why distance is NOT voltage-independent at defaults
Translation runs the axis at a **speed** `S ∈ [0, MOVE_CRUISE_MAX]` for a **duration** — the system
is purely time-based, no distance sensor or estimate. Start is ramped:
`S_cur ← min(S_cur + MOVE_ACCEL·dt, S)` (no lurch).

> ⚠ **This section previously claimed "the same distance every run (full or low battery)" on the
> grounds that the Pico closes an RPM loop with `THR_RPM_CLOSED_LOOP=1`. The code has that
> `#define` at 0** (`config.h:218`), deliberately and with reasons — see §9 and the `RPM_LOOP`
> note. **`THR_TRIM_EN` and `MOT_BAT_V_MAX` are also 0 by default**, so at shipped settings
> **no** voltage compensation is active and a timed move genuinely travels further on a full pack.

`S` maps to a commanded **throttle**, and throttle commands volts rather than thrust
(`RPM ~ duty·V_batt/Kv`, `thrust ~ RPM²`) — a T200 at the same PWM makes 3.71 kgf at 12 V and
6.7 kgf at 20 V. To make "duration × speed" repeatable across a discharge, enable **one** of:

| Route | Enable | Status |
|---|---|---|
| **`THR_TRIM_EN`** — slow per-thruster RPM trim, ~10 Hz, outside the fast loop | `THR_TRIM_EN=1` | **recommended**; not water-validated |
| **Battery feedforward** — mixer linearisation on pack voltage | `MOT_BAT_V_MAX=<full-charge V>` + `ESPNOW_EN=1` | needs the 2nd board broadcasting |
| ~~Pico closed-loop RPM~~ | `RPM_LOOP=1` | ⚠ **not recommended for stabilisation** — an RPM setpoint inside the attitude path oscillates (1° disturbance → spin-up/stop/spin-up). Architectural, not a tuning problem |

Until then, treat a timed move as repeatable only at a **constant** state of charge.

### 11.2 On-board braking
At the end of the duration the ESP32 does **not** coast — it applies **reverse thrust** along the
travel axis to null momentum:
```
brake demand = −axis · MOVE_BRAKE_GAIN · S          # opposite the cruise, scaled by speed
brake time   = MOVE_BRAKE_K · |S|   (seconds)       # more speed → longer brake
```
This is a timed reverse impulse based on commanded demand. It has no measured
vehicle velocity or position feedback and does not guarantee a stopping distance.
The default backend is open loop; the companion does not add a second brake pulse.

### 11.3 Smooth dive (no splash)
`DIVE` ramps the depth **setpoint** toward the goal at `MOVE_DEPTH_RATE` (m/s) rather than stepping
it, and `depth::update` (§4) tracks that moving target — a gentle descent/ascent instead of a lurch.
The same ramp smooths the depth hold on every other verb.

### 11.4 Signed relative turns and absolute headings

`TURN` carries a yaw-rate limit in deg/s, defaulting to `MOVE_YAW_RATE`.
Relative mode accumulates wrapped differences between successive valid yaw
samples and subtracts them from the requested signed angle. A +270° request
travels +270°, and ±360° requests perform a complete revolution. Absolute mode
uses `wrapPi(target − yaw)` to select the shortest path to the requested heading.
Both modes command the yaw-rate controller with angle error times `ATC_ANG_YAW_P`,
clamped to the requested rate. Near the destination, heading hold takes over.
Completion requires 300 ms within 0.03 rad and 5 deg/s. The command deadline
continues through settlement. `ARC` combines forward translation with a signed
yaw-rate target, on a clock. `DIST` with a turn is the measured one: a point runs along the arc from
rest to rest (0.10 m/s²), the position loop holds the hull on the point, and the yaw rate is the
arc's own plus 1 rad/s for each radian off its heading (`fused_distance.h`, `runCurve`).

### 11.5 Style, preemption, safety, feedback
`STYLE` delegates to the spin controller (§ stunt: N×360° roll) then re-levels.
The shared spin controller enforces twice the nominal rotation duration plus 5 s,
capped at 600 s, and preserves failure/timeout in the movement terminal outcome.
Pitch spins damp passive body rates through inversion to avoid Euler-roll discontinuities. The shared
STUNT/STYLE controller integrates signed body rotation in the commanded direction, so reverse
motion undoes progress and oscillation cannot satisfy a full turn. Every command has a
**timeout** (brakes out) and is **preemptible** — a new command takes over directly;
an explicit STOP uses the preceding travel axis and speed for its brake.
The safety monitor (tumble > `ST_ANGLE_MAX`, rate > `ST_RATE_MAX`, RPM/NaN) aborts + disarms; dives
are intended, so the depth-runaway check in AUTO guards the **setpoint** (`depth::target()`), not
the depth the leg started at — passing the current depth made the delta identically zero and left
AUTO with no depth protection at all (`AUDIT.md` B9). `progress()` (elapsed/duration, then
brake tail) feeds the `COMMAND_ACK` progress stream (`MV_STATE`/`MV_PROG`/`MV_TYPE` telemetry).
Normal completion, timeout and cancellation retain distinct terminal outcomes
associated with the movement sequence. DIVE timeout stops advancing the old depth
goal; it holds the current depth only when the existing finite/fresh depth checks
allow that measurement. See [`docs/MOVEMENT_RESULTS.md`](docs/MOVEMENT_RESULTS.md).

---

*Code map: estimation `drivers/bno085.cpp`; control `control/{attitude_control,depth_control,
pid,feedforward,mixer,calibration,autotune,movement}.cpp`; loop `tasks/task_control_loop.cpp`; Pico
`src/pico/main.cpp`. Parameters: `PARAMETERS.md`. companion comms: `COMPANION_COMMS.md`. Wiring:
`HARDWARE.md`.*

### Pico stall evidence

Stall eligibility measures forward magnitude from raw 1049 and reverse magnitude
from raw 48. A magnitude of at least 60 counts is eligible. Neutral, stop and
DShot command values are excluded. A stall requires armed/present status and
fresh eRPM-derived feedback, with near-zero filtered magnitude for longer than
RPM_FAULT_MS (1000 ms). Losing fresh RPM resets the evidence interval. The fault
uses the existing alert/warning path. Independent direction confidence and raw
sample provenance retain their existing meaning.

### Motor-calibration output admission

Motor calibration captures the active frame's output count at routine start and
uses it for sequencing, completion masks and progress. An output write must be
accepted before its response can be evaluated. Contention fails the routine with
an output-state warning. Successful or failed completion waits for override clear
before publishing its result. Abort publishes independently and retains pending
output clear. Each runtime calibration state-lock attempt waits at most 2 ms.
# Pressure sampling cadence

Both pressure profiles advance the existing MS5837 conversion and PROM-recovery
state machine once per sensor tick. Standard OSR 256 starts a sample every 50 ms
of wall time. OSR 8192 runs continuously. Conversion waits occur between ticks,
so IMU polling continues during them. Bus failures retain the 500 ms backoff and
bounded PROM recovery. Auto-zero rebases the accepted sample after committing
its reference, with a busy commit deferred to a later sample.

Fake-bus tests check both profiles, conversion deadlines, equivalent compensated
values, failure recovery, PROM CRC refusal and clock rollover. Actual shared-bus
latency and IMU cadence require installed-hardware qualification.
