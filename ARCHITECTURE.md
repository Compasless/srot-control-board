# SROT — Architecture, Control Loop & Tuning

How SROT is built and how it flies. Firmware architecture, the full control loop, flight
modes, the MAVLink/ROS workspace/Bondor interface, and the tuning & calibration playbook. Hardware
wiring is in `HARDWARE.md`; parameters in `PARAMETERS.md`; status/roadmap in `ROADMAP.md`.

---

## 1. Dual-core architecture

Custom MAVLink-native flight-controller firmware for an ESP32 DevKit V1. **Core 1 is the
flight core** (nothing else runs there); **Core 0 handles comms + UI**. One global
`SystemState g_state` (in `main.cpp`) has six sub-structs, each with its own mutex.

| Task | Core | Prio | Rate | Job |
|---|---|---|---|---|
| `Task_SensorRead` | 1 | 6 (4 with ICM, below the thruster output) | 500 Hz nominal; with ICM it runs as fast as the shared bus allows, about 125 Hz, draining every BNO packet each pass | BNO085 + Bar30 + ADC → `SensorState`. With ICM the BNO is read in 32-byte pieces, about 0.8 ms each, so the ICM is never locked off the bus for longer than one piece |
| `Task_IcmRead` (ICM profiles) | 1 | 7 | 500 Hz data-ready wake (`SROT_ICM_ODR_CODE` 0x0f; UI filter held at about 92 Hz), 1 ms retry timeout | ICM raw samples and, in the control profile, attitude and rates → `SensorState` |
| `Task_ControlLoop` | 1 | 5 (6 with ICM) | 500 Hz | modes → cascade PID → mixer → `ThrusterState` |
| `Task_DShot_RMT` | 1 | 5 | 500 Hz | thruster output (RMT DShot, or Pico link) |
| `Task_MAVLink` | 0 | 2 | 100 Hz | MAVLink RX/TX, params, deferred flash |
| `Task_UI_Status` | 0 | 1 | 30 Hz | OLED (+ "Booting SROT" splash) + PCA9685 aux + RGB |
| `Task_Buzzer` | 0 | 1 | 200 Hz | buzzer melodies/alerts (uniform timing); self-detects events, gated by `BUZZ_MASK` |
| `Task_LoRa_SD` | 0 | 1 | 8 Hz LoRa slots, 20 Hz maintenance | LoRa mission RX and GCS link, SD log, ESP-NOW |

Control and DShot target **2 ms (500 Hz)** on the 1 kHz FreeRTOS tick.
This is a requested period. Measure actual rates from the completion counts.
In ICM builds, IcmRead runs at priority 7 and Control at 6. DShot and
SensorRead share 5. Each Control pass must block to give both tasks time.
This avoids sharing a tick between the AUTO cascade and its consumers. Control
and DShot use the kernel delay result. If the next release is already due,
each sleeps one tick and schedules from its actual wake time. This includes
preemption between reading the clock and blocking. Strict overruns and
skipped releases are counted separately. Neither loop replays overdue work.
Sensor age limits, output authority and safety messages are unchanged.

On the Xtensa ESP32 with ICM control, the main control and output loops,
movement update, attitude and depth controllers and allocation functions
use instruction RAM to reduce the cost of fetching code from external flash.
They still call routines in flash and require an enabled cache. Check the
linked IRAM size and the five-second AUTO timing windows on each release.

ICM control builds publish each BNO tilt reference immediately after polling,
before pressure and calibration processing. The sensor mutex wait is one tick.
A retry retains the original receipt stamp. Alignment changes apply with the
next BNO reference. Publication misses and estimator decisions are counted
in the five-second navigation window.

UART2 starts draining the Pico RX FIFO at 32 bytes. A failed CRC advances
the scanner one byte before searching for another frame in the bounded batch.
A new run needs a recent compatible build ID. Once armed, uninterrupted,
CRC-valid primary telemetry keeps that boot qualified if identity repeats
go missing. A link timeout, uptime regression, startup neutral, invalid ID
or incompatible protocol ends continuity. Recovery still requires a fresh
compatible identity. Recovery reports the cause on entry via STATUSTEXT.
When an intentional disarm alone has stopped output (reason 8), the Pico
restarting its neutral timer adds no second warning. The operator sees
`Output stopped by disarm`. Faults such as stale demand still report separately.
The original identity stamp still expires for pre-arm and MAVLink reporting.

### Shared-state contract
- Take one mutex, copy fast, release. **Never nest locks; never hold a lock across I/O**
  (I2C/serial/SPI/flash) → structurally deadlock-free.
- Real-time Core-1 tasks use short (2 ms) timeouts via the `StateLock` RAII guard and
  **skip a cycle on miss** rather than block. `StateLock`'s default timeout is bounded
  (20 ms), so a comms handler can never freeze forever on a contended mutex.
- **No flash write ever happens on the flight loop** — calibration- and autotune-complete
  set a pending flag; Task_MAVLink on Core 0 performs the NVS write and is the single
  command-dispatch owner for UART and queued LoRa requests. This prevents overlapping
  `Preferences` transactions. Runtime parameter and calibration saves require a
  confirmed disarmed state. A busy state lock retains the request. PARAM_SET keeps
  its latest requested value per key, allowing live tuning while flash waits.
- `g_params` is written from both cores. Readers rely on aligned 32-bit hardware
  accesses; there is no coherent multi-field snapshot or language-level
  synchronization for the whole object. This remains a separate concurrency limit.

---

## 2. The control loop (per 2 ms tick)

```
[Core 1] BNO085 (onboard 9-DOF fusion) ──INT-gated I2C──┐
  Task_SensorRead ── fused quaternion→euler, gyro, gravity, depth, battery
        │ publish → g_state.sensors (short lock)
        ▼
  Task_ControlLoop  (dt = 0.002 s)
    readInputs()   snapshot sticks/attitude/rates/depth/mode (short locks, zero-init)
    calibration::update()            (advances any active cal routine)
    arming / safety-monitor checks   (disarm takes precedence)
    failsafe check                   (leak / low-batt / GCS-loss → SURFACE)
    mode dispatch → 6 body demands (roll,pitch,yaw,throttle,forward,lateral)
    motor-test override?  yes → drive one motor raw, skip the mixer
    mixer::mix()   6 demands → 8 normalized outputs (vectored-6DOF, uniform saturation)
    mixer::toDshot() thrust-shape + per-motor direction → DShot values
        │ publish → g_state.thrusters
        ▼
  Task_DShot_RMT  →  RMT DShot (or UART to the Pico co-processor)
```

### Sensing

Before initializing each I2C peripheral, startup checks the bus with both GPIO
outputs released. For a low SDA on a released SCL, it tries up to nine
open-drain clock pulses, waits for the clock to rise on each pulse, and sends
a STOP once SDA is released. A line that stays low produces a startup warning.

The BNO085 sensor task processes each SH-2 report in a packet and keeps
independent receipt times for attitude, rate, gravity, linear acceleration and
magnetic field. Up to four packets are serviced per task pass. Reports received
during synchronous SH-2 configuration calls are discarded. The normal poller
publishes samples after the post-reset recovery window.

BNO085 recovery closes the current SH-2 session before reopening it. A failed
product-ID exchange releases its partial session. A failed reconnect clears
attitude and gyro freshness, then retries after one second. Reports are polled
only after a successful reopen. Each new session gets time to deliver its first
attitude report. Failed I2C writes return a transport error to SH-2 so its
backpressure loop can exit. The ESP32 build applies a 150 ms reply deadline
to SH-2 operations that lack one. Transports can exceed that deadline while
a bus transaction is in progress. The build pins the SH-2 library version so
it can apply the deadline to a known source.

The optional `esp32-icm-bench` profile acquires ICM-42605 gyro and acceleration
at a configured 200 Hz using GPIO13 data-ready timestamps on the 400 kHz sensor
bus. The data-ready interrupt wakes a dedicated worker directly. A 1 ms
timeout covers configuration, admission retries and recovery when an
interrupt is absent. ESP-IDF serializes each transfer on I²C0. The slow task
publishes the BNO tilt quaternion with its original host receipt timestamp
for the ICM control estimate. ICM profiles build the ESP-IDF 4.4.7 I²C
completion-timeout correction for both Wire ports. A clean build retrieves
the checksum-pinned upstream driver source. A stalled I²C transfer can
still delay both sensor tasks. This logging profile refuses arming.
BNO085 dynamic calibration runs in memory. Automatic calibration
saves to BNO085 flash are disabled during temporary ICM captures.
Named telemetry includes
`ICM_OK`, `ICM_N`, `ICM_MISS`, `ICM_IO` (ICM I2C transfer errors),
`ICM_AGE` (maximum sample age at sensor-state publication, ms),
`ICM_GAP` (longest interval between accepted data-ready edges, ms),
`ICM_LATE` (accepted intervals of 20 ms or more),
`ICM_TASK` (maximum interval between ICM worker passes, ms),
`ICM_BNO` and `ICM_BARO` (maximum poll durations, ms), and the six raw axes.
The pinned I²C0 driver also measures individual master calls, including
port wait, interrupt completion and any recovery. The three device histograms,
task completions and release overruns share a five-second window. Core 0
swaps the accumulator and formats the closed window outside the critical
section. [The timing contract](COMPANION_COMMS.md#navigation-task-and-i²c0-timing)
defines the units, bin limits and missing data rules. No timing observation
extends a sensor deadline or grants output permission.
The acquisition worker also reports GPIO edges (`ICM_EDGE`) and runtime
restarts (`ICM_REINIT`). `ICM_SKIP` counts edges already too old to read.
`ICM_DEFER` counts bus-admission deferrals and can include multiple
attempts for one edge. `ICM_OVR` counts completed reads discarded when
a newer data-ready edge arrived during the read. In the control profile,
`ICM_ARM_LK` counts samples without a confirmed arm state: the control task publishes the
arm state it reads under `mtx_control` lock-free, and the worker reads that, because it
outranks the control task and a try of the lock failed whenever it preempted the holder.
It now grows only if the control task stops publishing for 10 ms.
At 35 ms without a sample, a one-time status
read reports whether the sensor has data ready (`ICM_ST_RDY`), reports
no data ready (`ICM_ST_0`), or fails to answer (`ICM_ST_IO`). These
counters describe the observed outage and do not refresh the gyro.
The driver expects
device ID 0x42 at address 0x68. GPIO13 belongs to RMT thruster 3 in RMT builds.

`python tools/icm_timing.py capture COM9 icm-timing.json` records a
65-second disarmed timing run. `python tools/icm_timing.py report icm-timing.json`
rechecks an existing capture offline. The timing screen uses at least 20
seconds after startup and requires at least 190 accepted samples/s and no
20 ms sample-age or interval violation. The age and gap maxima are measured
since boot. The interval counter catches brief outages between GCS reports.

To measure the mount with the disarmed logging firmware, run
`python tools/icm_mount.py capture COM9 icm-poses.json` with pyserial and
pymavlink available. The six prompts refer to the hull's forward-right-down
body frame. The tool pairs axes from fresh raw samples and reports fit
residuals, mounting flags, and chip-axis acceleration-offset flags. The
offset fit uses the equal gravity magnitude across opposing static poses.
`python tools/icm_mount.py fit icm-poses.json` repeats the fit offline.
For an assisted capture, hold one position and run
`python tools/icm_mount.py capture-pose COM9 bottom_down bottom.json`.
Repeat for each distinct pose and pass all six JSON files to `fit`.
Add `--baud 1000000` when capturing from the direct USB check profile.

The current Mongla hull's measured rotation is built into
`esp32-icm-mongla` and its disarmed USB companion
`esp32-icm-mongla-usb-check`. The six-pose fit used eight stationary samples
per direction and had a worst residual of 2.82 degrees. The angles apply to
this mounting. Repeat the fit and the motion checks after moving the sensor.
The propulsion commissioning profile requires active frame 4 at arming,
uses 115200 baud USB, and records ICM rate and ESC evidence to SD when
available. It sends open-loop DShot demand. The first runs under load provide
the motor-harmonic evidence for selecting RPM notch sources.
Both Mongla profiles use DIO flash at 80 MHz and compile with -O2.
Install the matching bootloader at 0x1000 when upgrading the flash clock
and the application at 0x10000. Preserve the partition table and NVS.
Both profiles subtract the measured chip-axis acceleration offset before
rotating specific force into the hull frame. This corrects ICM tilt checks,
fused distance, and the inertial contribution to depth damping.
Raw ICM samples in diagnostics and logs retain their original values.

For an output-isolated control build, extend `esp32-icm-bench` in a local
PlatformIO config and inherit its build flags. Add `-DSROT_ICM_CONTROL`
and `-DSROT_ICM_ROLL_DEG=<measured>`, `-DSROT_ICM_PITCH_DEG=<measured>`,
`-DSROT_ICM_YAW_DEG=<measured>`. They define the Z-Y-X proper rotation
from the chip axes to the vehicle's forward-right-down body, in degrees.
After applying the measured mount to the output-isolated USB build, use
`python tools/icm_mount_verify.py capture COM9 roll roll.mav` with the default
telemetry periods and the estimate fully ready. Start level and still, lower
the right side smoothly, pause, return to level, and hold still. Repeat with
`pitch pitch.mav` (nose up first) and `yaw yaw.mav` (nose right first). Use
about two seconds per motion and one or two seconds still before and after
the moves. `report roll roll.mav` repeats the analysis offline. The verifier
pairs the ICM body rates in ATTITUDE with the BNO rates in SCALED_IMU2 from
the same telemetry snapshot. It requires agreement in both directions and
checks the independent reference remained ready through each move.
A single gravity pose constrains only two mounting degrees of freedom.
`ICM_CTRL=1` indicates usable ICM attitude and rates in this build.
`ICM_REF=1` also requires a fresh accepted BNO tilt correction.
`ICM_CTL_LO` counts transitions from both conditions being ready to
holdover or unusable attitude, so every BNO tilt pause a turn or a rocking hull makes
counts. `ICM_LOST` counts only the attitude itself going unusable, what the control
loop treats as a lost IMU: read it, not `ICM_CTL_LO`, after a water run. The depth
estimator keeps the ICM's vertical acceleration through a tilt holdover. For combined bench qualification run
`python tools/icm_timing.py --require-control capture COM9 icm-control.json`
with the measured mount. This checks both conditions during the measurement
window and rejects readiness losses recorded anywhere since boot, including
losses between reports and before the measurement window. The warmup option
only defers rate and snapshot checks. Boot-wide sample age and gap maxima
still apply.

Add `-DSROT_ICM_OUTPUT_ISOLATED` for controller bench validation. The
firmware refuses arming, asserts Pico e-stop, and sends disabled outputs
with zero commands. It also skips saving BNO085 calibration. CI builds
`esp32-icm-control-check` with this gate, illustrative zero mounting angles,
a four-section notch bank, and `SROT_ICM_VIBRATION_LOG`. Bench checks of the installed mount need the
measured angles.

With `SROT_ICM_VIBRATION_LOG`, the SD task writes a matching `icmNNN.bin`
beside `logNNN.bin`. The records contain every queued ICM data-ready
timestamp, raw chip axes, and the accepted sample index. The same file
contains per-ESC mechanical RPM evidence with observed age and the driven
output mask at about 20 Hz. Both use the ESP32 boot clock. The ICM task
queues without blocking, and the SD task writes bounded batches. Missing
indices identify capture loss in the middle of a run. Core 0 keeps its
existing SD/LoRa scheduling and firmware reports logger startup or write
failure through STATUSTEXT. Measure slot loss and sensor timing with the
logger enabled during commissioning.

The ICM control build writes SROTICM4 and includes controller comparisons at
up to 100 Hz. Each records the shaped body-rate target before the PID
target filter, the measured body rate before the RPM notch, the mode,
and the axes limited by the allocation calculation. A tracking flag
excludes inactive, overridden, stale-sensor and unpublished output
ticks. The flag represents the firmware's requested control path.
Actual ESC response is separately observable in the RPM records.

A filter record pairs the body rates entering and leaving the RPM notch
at each fresh gyro edge taken from the ICM handoff. The log can include
earlier samples used to advance the notch before the latest PID input. Both
vectors use the same gyro timestamp. The low four bits of the status byte
identify contributing sections in build-list order. The high four bits
identify sections fully blended in and tracking a usable RPM centre.
A separate sequence exposes capture drops. Disarmed records contain the
same body rates on both sides. The analysis tools also read the previous
SROTICM1 raw, SROTICM2 controller and SROTICM3 filter captures.

The output-isolated `esp32-icm-usb-check` build streams the same SROTICM4
records directly to a PC at 1 Mbaud, so commissioning can proceed without
an SD card. It keeps the usual MAVLink telemetry and uses an opaque MAVLink
2 TUNNEL payload with a `SROTICM4` signature and up to three records.
The USB stream is excluded from the LoRa tap. The host capture is passive
and needs exclusive access to the USB serial port. Use
`python tools/icm_usb_capture.py COM9 capture.bin --seconds 60 --disarmed`
with pyserial and pymavlink, then analyze `capture.bin` with
`tools/icm_vibration.py`. The capture requires an ICM USB profile and the
standard firmware still uses 115200 baud. The isolated profile refuses
arming, so it can verify sample coverage and timestamps. Loaded RPM and
rate-tracking validation requires a separate run on qualified control firmware.

The ICM-control path uses stationary gyro bias calibration and ICM quaternion
propagation. The BNO085 seeds attitude and contributes tilt corrections
matched by host receipt time. The ICM can provide brief tilt holdover during
quiet conditions when the BNO reference lapses. Arming and acceleration aiding
require a recent independent tilt reference. The existing BNO calibration routines and SCALED_IMU2 retain
their BNO measurements. The controller, ATTITUDE stream and fused DIST path
consume the ICM estimate. The worker publishes a compact, coherent control
snapshot before mirroring it into the general sensor state for telemetry.
The handoff also retains the four most recent unread gyro samples, in
order. The 500 Hz loop takes the snapshot after its other input reads.
The notch, derivative and feedback slew monitor advance through earlier
fresh gyro timestamps when several arrive between control ticks. The
newest gyro and attitude drive the tick's single controller output.
Expiry and estimator or filter source resets clear measurement history.
The handoff can withdraw the estimate during a telemetry lock miss.
Its short critical sections only transfer the bounded snapshot and rates.
See ALGORITHMS.md for freshness and rate shaping.
RPM speed control and RPM-based thrust-trim learning are inhibited in the
ICM-control build. The optional gyro notch consumes RPM evidence exclusively
as a frequency hint.

All ESP32 profiles advance Bar30 startup, recovery and pressure conversions
across sensor ticks. Boot sends one reset, then starts reading one PROM word
per tick after the reload delay. Depth becomes healthy after the first valid
pressure conversion following a CRC-checked calibration load. Depth freshness
and the controller's pressure derivative use the pressure conversion midpoint
on the ESP32 clock. The standard
profile retains OSR 256 at a wall-clock 20 Hz.
The ICM Mongla profile, its USB check and `esp32-bar30-osr8192` use
continuous OSR 8192 conversions. On the Mongla bench, OSR 256 gave
26–35 mbar spikes with the hull stationary, causing repeated pressure
withdrawals. The jitter gate and freshness checks stay in effect.
In ICM builds the I2C0 callback distinguishes a transfer refused before
bus access from an actual wire failure. For the first refusal during a
conversion pair, SensorRead discards both values and starts a new pressure
conversion on its next poll. A second refusal or any wire error uses the
usual 500 ms backoff. If publishing a valid pair misses the sensor mutex,
the next pass can publish it with the original stamp while it remains
healthy and fresh. These paths do not change depth mode admission or faults.
After a failed reset, PROM transfer or CRC check, SensorRead inspects the
shared pads under the port lock before retrying RESET and reloading the PROM.
SDA/SCL high means idle. A device NACK does not justify taking the pins from
I2C0 or sending clocks to the BNO and ICM. Only SDA low with SCL high calls
for nine open-drain SCL pulses and STOP. A held SCL defers the attempt.
A missing plausible pair for 1500 ms discards both conversion halves and
uses the same path. Timely but noisy pairs keep their jitter history.
The ICM build takes the IDF I2C0 master mutex with zero wait and never
remaps an in-use port. A busy port defers the clear, with a 2 s backoff
after 50 ms of contention or a held line. The clock train has at most
215 us of explicit waits. No sensor-state lock is held during bus work.
STATUSTEXT shows SDA/SCL before and after each attempt, observed rising
clocks, idle, STOP or held lines, then the first valid pressure. BAR_CLR
counts clocked recoveries and driver resets, excluding idle probes.
The patched ICM driver counts only consecutive NACKs on I2C0. A successful
IMU transfer clears that port's streak. Ten consecutive NACKs still reset
the controller, and timeout and stuck-line recovery remain independent.
An absent Bar30 on idle lines costs one failed RESET transfer per runtime
retry (8 ms Wire budget). Backoff returns to SensorRead, which polls the
BNO first on its next pass. The host hot-unplug test models this budget.
It does not bound a physical short on the shared lines, scheduling delays
or time until the estimator accepts another BNO reference.
The depth gate stays closed until a new valid pair.

Scheduled SCALED_PRESSURE2 runs just after heartbeat. A rejected heartbeat,
pressure or attitude write stays due for the next fresh snapshot. Small
pressure slips preserve phase. A slip of half an interval or more restarts
the pressure schedule.
Neither path waits for conversion completion inside a sensor tick. I2C transaction
latency and timing alongside the IMU still require installed-hardware checks.

Attitude comes from the **BNO085's onboard sensor fusion** (accel+gyro, **mag never fused**) —
a ready GAME_ROTATION_VECTOR quaternion at 400 Hz over I2C, read **INT-gated** (only when the
sensor signals a full packet). SROT does not run its own EKF. Quaternion→euler clamps the
`asinf` argument (NaN guard). Bar30 depth (~20 Hz) and battery/leak ADC (~10 Hz, 4× oversample)
are decimated off the 500 Hz path. On a BNO reset, rotation samples are held for 150 ms.

Excluding the magnetometer from the fusion is the deliberate trade that makes attitude immune
to thruster current — an in-hull compass reads the motors, not the earth. The consequence is
that yaw is **relative** (arbitrary zero, drifts ~0.5–3 °/min). `control/yaw_ref` optionally
buys the earth reference back with a **one-shot** magnetic alignment at boot (`MAG_YAW_REF`,
default off): the mag is read once while disarmed and still, an offset is computed, and the mag
is never consulted again. The offset is applied at the single point where yaw is published, so
every consumer sees one consistent heading. See ALGORITHMS.md §1 and PARAMETERS.md.

### The cascade (STABILIZE / DEPTH_HOLD / SURFACE) — `control/attitude_control.cpp`
```
outer (angle):  desired_rate = (target_angle − measured_angle) × ATC_ANG_*_P
inner (rate):   torque       = PID(desired_rate, gyro) + ATC_RAT_*_FF · desired_rate
```
- Roll & pitch are angle-stabilized (stick → target lean, with `PILOT_EXPO`).
- **Yaw**: active stick = fine rate command (`PILOT_YAW_RATE` deg/s); centred stick =
  **heading-hold** (captures heading on arm and on mode entry, holds via `ATC_ANG_YAW_P`).
  AUTO goes further and sets the target explicitly via `attitude::holdYaw()`: every translate
  leg locks the heading it began with, and a finished `TURN` locks the heading it was
  *commanded* to reach. `MANUAL` (mode 19) has **no** heading or attitude hold at all — it is
  raw passthrough, an escape hatch rather than a driving mode.
- PID (`control/pid.h`): derivative-on-measurement (no setpoint kick), integrator clamp
  `ATC_RAT_*_IMAX`, output clamp ±1; wrap guards NaN.

### Flight modes & on-arm behaviour
Zero mixer demand maps to logical neutral (1048) with the default zero idle.
The Pico sends DShot motor-stop (0) to the ESC for that command. Stabilized
modes may apply corrective thrust as soon as they are armed; automatic and service
modes can command motion. Choose the mode before arming:

| Mode (custom_mode) | Attitude | Depth | Hands-off behaviour |
|---|---|---|---|
| MANUAL (19, default at boot) | none (passthrough) | none | Thrusters stopped; won't drive or self-level |
| STABILIZE (0) | level + heading | none | Holds level/heading; **no depth hold** → non-neutral sub drifts vertically |
| ACRO (1) | none (rate-only) | none | Zero thrust; no self-levelling |
| DEPTH_HOLD / "Alt Hold" (2) | level + heading | **holds captured depth** | Holds attitude **and** the depth it was at on entry |
| SURFACE (9, failsafe) | level + heading | → 0 m | Ascends to the surface |
| MOTOR_DETECT (20) | — | — | Pulses each thruster to detect direction |
| AUTOTUNE (21) | relay excitation | optional tune phase | Safety-monitored control-loop tuning |
| MOTOR_TUNE (22) | tuning routine | monitored | Per-thruster characterization/tuning |
| AUTO (23) | heading + commanded motion | held/ramped target | Executes one SROT_MOVE primitive at a time |
| STUNT/PATTERN (100/101) | scripted | mode-dependent | Cmd-triggered rotations/sequences |

**Arming is refused** in STUNT, PATTERN, AUTOTUNE, MOTOR_TUNE and MOTOR_DETECT, and while an
`ATUNE`/`USER_5` autotune is pending (`arming::canArm`, not bypassed by `ARMING_CHECK=0`):
each would start a scripted, full-authority manoeuvre the instant the vehicle armed. Arm in a
flight mode, then select them.

Entering **Depth Hold** captures the *current* depth as target (it doesn't dive to a
preset); the throttle stick slews the target and re-locks on release. **No mode holds
horizontal position** (no GPS/DVL/flow fusion yet) — current can drift the sub sideways.

The focused mode set covers everyday piloting, mission execution and service work.
Richer mission sequences belong in the ROS workspace. DEPTH_HOLD, AUTO and PATTERN
require healthy, fresh depth data; refusal falls back to STABILIZE and reports
`Depth refused: baro jitter ... mbar`, `Depth refused: baro read failures` or
`Depth refused: baro not initialised`. SURFACE retains an open-loop ascent fallback.

### The mixer & thrust shaping — `control/mixer.cpp`
Frame 4 selects the owner-numbered seven-thruster Mongla geometry. M1/M4 provide
depth and pitch, M2/M3 sway and yaw, M5 surge, and M6/M7 roll with shared heave.
The geometric allocator retains CAD offsets, redundant vertical allocation and
delivered-authority feedback. Positive yaw maps to negative body Mz. M8 is
disabled at both output processors. See [the thruster map](docs/THRUSTER_MAP.md).

Frame 0 maps six body demands → 8 thrusters via a fixed **SUB_FRAME_VECTORED_6DOF** matrix (M1-4
horizontal = yaw/surge/sway; M5-8 vertical = heave/roll/pitch). Saturation scales each
four-motor group independently, preserving its internal ratios without reducing
the other group's authority. Each output → DShot via: direction
(`MOT_n_DIRECTION` × detect sign) → centre→neutral 1048 (or `MOT_SPIN_ARM` idle) → thrust
linearization (`MOT_THST_EXPO`) → deadband lift into `[MOT_SPIN_MIN,1]` → 3D band
(1049-2047 fwd / 1047-48 rev).

### Thruster backend (`config.h THRUSTER_BACKEND`)
- **RMT** — on-board ESP32 DShot on the 8 thruster pins; rebuilds a frame only on change,
  always re-emits; its first disarmed write builds a complete DShot-0 frame. No RPM.
  Disarm clears motor-test overrides, and both the control publisher and output task
  force zero throttle/normalized demand when the output snapshot is disarmed. This
  final permission gate applies to RMT and Pico alike.
- **PICO** (default) — the task sends the 8 throttle values to a **Pico 2 co-processor** over
  UART2. The Pico drives bidirectional DShot and returns RPM + fault flags → `ESC_STATUS` +
  a `STATUSTEXT` on a fault. Wiring: `HARDWARE.md`.
  The Pico *can* also close a per-motor **RPM PI** loop (`RPM_LOOP=1`, boot default
  `THR_RPM_CLOSED_LOOP` = **0**), but that is **off on purpose**: an RPM setpoint inside the
  stabilisation path makes the vehicle oscillate. RPM is used for telemetry, health and the
  slow `thrust_trim` gain — not as a control setpoint. See ALGORITHMS.md §9/§11.1.

Both backends now require a fresh control publication and recent arming authority
at the final output boundary. The software age policy is 20 ms; a fault latches
until a fresh disarmed publication and authority observation, followed by a later
arm. A task stall is not a measured physical stop bound. See
[`OUTPUT_PERMISSION.md`](docs/OUTPUT_PERMISSION.md) for recovery, tests, alternate
RMT build selection and the independent hardware qualification still required.

Pico protocol 3 adds a CRC-covered active-output mask to every command. Disabled
outputs emit DShot 0, including RPM idle, startup and beacon paths. Paired firmware
is required. Protocol 2 introduced startup qualification and sequence-correlated SURFACE
recovery after link loss or reboot while armed. A newly published SURFACE demand,
fresh compatible link, normal output permission and 400 ms of neutral precede
propulsion restart. The Pico separately monitors actual output cadence. Arming
checks compatible identity, link, active-frame ESC presence and startup/fault
status. Deploy paired Hengla/Pico images. Installed recovery remains unverified.

For ESC diagnostics, the ESP32 sets the optional protocol 3 flag
`TL_FLAG_ESC_STATS` when an output mask is configured. In bidirectional mode
the Pico takes one-second differences of the four reply counters for each pin.
The Pico starts with all DShot pins as SIO inputs. The first CRC-valid
command mask determines which drivers can own pins. Both backends leave
inactive pins in SIO input mode with the digital input buffer disabled,
output enable forced off, a high output latch and a weak pull-down. Clearing
IE after GPIO setup prevents [RP2350-E9](https://datasheets.raspberrypi.com/rp2350/rp2350-datasheet.pdf#page=1359)
leakage on A2. In the standard build GP13 remains input-disabled during seven-channel passthrough.
Active pins regain input sensing when PIO takes ownership. With IE clear,
the input status bit cannot be used to infer the physical pin voltage.
This avoids driving GP13 low at boot on a seven-output frame. Disarmed mask changes rebuild the drivers. The Pico skips inactive bidirectional
transfers entirely. A mask change clears the affected speed history, drops
the partial diagnostic window and discards a queued reply on reactivation.
The USB debug printer has an independent baseline. With M8 inactive and
the Pico disarmed, GP13boot and GP13 show hex CTRL/STATUS/PAD at setup and
at print time. Core 1 sends the completed
window after regular telemetry over UART2. Older firmware on either processor
continues using the same command and telemetry layouts without these diagnostics.
The ESP32 reports the rates over USB MAVLink and the companion router, outside
the control path. They never refresh the Pico link or qualify an ESC for arming.
The additional protocol 3 flag `TL_FLAG_EDT` requests extended telemetry.
After one second of disarmed stop with replies, the bidirectional Pico driver
sends ten consecutive volatile command 13 frames per active channel with the
telemetry bit. Bluejay v0.21.0 [starts a new command at zero](https://github.com/bird-sanctuary/bluejay/blob/v0.21.0/src/Modules/Isrs.asm#L219-L229)
and [requires six repeats](https://github.com/bird-sanctuary/bluejay/blob/v0.21.0/src/Modules/DShot.asm#L98-L103).
Seven identical frames are the minimum to reach the threshold.
Arming, an e-stop or a beacon interrupts a partial burst. An absent ESC or
loss of the request resets qualification. Passthrough owns the pins exclusively.
No settings-save command is sent. Optional observations expire with the reply
window and cannot change thrust, link health or arming.
See [ESC reply diagnostics](COMPANION_COMMS.md#esc-reply-diagnostics).

### Safety & housekeeping
Leak, low-battery and GCS-loss failsafes request SURFACE. With `ARMING_CHECK=1`,
fresh Hall power-cut telemetry refuses arming with `PreArm: thruster power cut`.
The C3 Hall board owns the physical power cut. The motor-test keep-alive runs at
2 Hz with auto-disarm. NVS writes are deferred to Core 0 while disarmed.
All six task stack high-water marks are streamed as `STK_*`.

---

## 3. MAVLink / high-level compute / Bondor

Hengla reports `MAV_TYPE_SUBMARINE` + `MAV_AUTOPILOT_GENERIC`. It is a custom
autopilot with its own version and command contract. Bondor is the primary
configuration and operator interface; ArduPilot-gated setup pages in QGC/BlueOS
are not the supported configuration path. See [docs/BLUEOS.md](docs/BLUEOS.md).

- **Transport:** the high-level compute connects directly to the board over USB
  serial, MAVLink 2 at 115200 baud by default, sysid/compid 1/1. The optional
  `esp32-usb-1m` bench build requires a matching host rate.
- **Teleoperation:** `MANUAL_CONTROL` supplies pilot axes and buttons. A fresh sender owns the stream for one second after its latest accepted receipt. Competing senders are ignored, and held buttons are rebaselined on acquisition. `PILOT_SRC` reports the source identity over USB and LoRa.
- **Autonomy:** `MAV_CMD_SROT_MOVE` (31000) enters AUTO (23) for on-board primitives
  with progress and terminal results. This is distinct from an ArduSub GUIDED
  position-target interface; horizontal navigation/position hold is not implemented.
- **Mode IDs:** existing mode integers remain fixed for companion compatibility.
  The additional service and mission modes are listed above.
- **Persistence:** NVS (`Preferences`), parameters in `srot_prm` and calibration in
  `srot_cal`. Saves run under the single comms owner on Core 0, outside state-lock
  scopes and after confirming disarm. Both CPUs can pause during these disarmed
  writes. Startup migrations and defaults resets retain their existing behavior.

Start with [High-level Compute Integration](HIGH_LEVEL_COMPUTE_INTEGRATION.md);
[COMPANION_COMMS.md](COMPANION_COMMS.md) remains the authoritative wire contract.

---

## 4. Tuning & calibration

### A. Calibration playbook (fresh vehicle; use the MAVLink commands through Bondor/a client)
1. **Gyro** — hold still; `PREFLIGHT_CALIBRATION p1=1` → `gyro_off`.
2. **6-point accel** — 6 orientations (follow the calibration prompts); `p5=1` → `accel_off/scale`.
3. **Compass** — figure-8; `DO_START_MAG_CAL` (mag is off in normal ops, so this is optional).
4. **Baro/depth-zero** — at surface; `p3=1` → `baro_zero`.
5. **Motor-direction detect** (mode 20 or `DO_MOTOR_TEST`) — store per-motor sign → `motor_dir[8]`.
6. **Level/AHRS trim** — sub physically level; `p5=2` → `level_trim`.
Persist with `PREFLIGHT_STORAGE`.

### B. Cascaded PID tuning (inner first)
1. **Inner rate loop (ACRO):** raise `ATC_RAT_*_P` until crisp, just below oscillation; add
   `ATC_RAT_*_D` to damp overshoot, `ATC_RAT_*_I` for steady-state (clamped by `_IMAX`).
2. **Outer angle loop (STABILIZE):** raise `ATC_ANG_*_P` until attitude holds firmly.
3. Per axis: roll/pitch similar (vertical thrusters); yaw wants higher P / lower I.
4. Optional `ATC_RAT_*_FF` (start 0) sharpens small-command response.

**Hydrodynamic notes:** trim buoyancy/ballast *first* (the `LEVEL` cal only removes sensor
mounting offset). Added mass + drag heavily damp the plant → tolerate higher P, less D than
air. Vertical/horizontal planes are decoupled by the mixer, so tune them independently.

### C. Precision / micro-movements
`MOT_SPIN_MIN` (raise until the smallest input just moves a prop, no lurch) · `MOT_THST_EXPO`
(low-end linearizer, default 0.65) · `PILOT_YAW_RATE` (low = gentle yaw, centre holds
heading) · `PILOT_EXPO`/`PILOT_SPEED` (fine centre resolution + delicate translation).

### D. Relay auto-tune (Åström–Hägglund), `ATUNE=1` or `MAV_CMD_USER_5`
The tuner snapshots `ATUNE_AXES` at entry (roll 1, pitch 2, yaw 4,
depth 8, default 15). It runs selected rate phases before angle phases
and depth. A rejected rate skips its dependent angle. Accepted phases
survive a measurement failure. A safety abort or operator cancellation
restores the original gains. Disarm cancels an active tune. Setting
`ATUNE=0` only clears a pending trigger while disarmed. See
[the relay algorithm](ALGORITHMS.md)
and [results](COMPANION_COMMS.md#autotune-results).

### E. Stunt / pattern
`STUNT_SPIN_CNT`, `STUNT_RATE` (default 1 × 90°/s), `HEADROOM_DEPTH` (0.5 m). During a stunt
the active axis bypasses the angle limit; the passive axes stay in STABILIZE — tune those first.
STUNT and AUTO STYLE complete from net gyro-integrated rotation in the commanded direction.
Reverse rotation subtracts from progress, including motion behind the starting angle.

---

## 5. Why SROT for autonomous missions and ROV work

SROT is our preferred architecture for this vehicle: a ROS workspace owns perception
and mission sequencing, the board owns fast attitude/depth control and primitive
execution, and Bondor owns the operator workflow. The focused mode set and integrated
RPM feedback serve those tasks directly.

See [Hengla vs ArduSub](docs/VS_ARDUSUB.md) for the design rationale and current
implementation boundaries, including the horizontal position-hold integration work.

### Pico 2 USB ESC maintenance

**Optional Mongla harness with M1 on GP13.** The standard `pico` image uses
GP6 for M1. Only use `pico-m1-gp13` if fault isolation points to output 1
and the M1 signal has been moved to the spare output 8 header. Keep M2–M7 on
GP7–GP12. GP6 is parked with output and input disabled from boot through
4-way service. GP13 now carries M1, including its telemetry, boot restart
and 4-way index 0. The GP13 debug registers now describe an active pad.
Logical M8 stays disabled. Only the seven-channel mask `0x7f` is accepted.
Bidirectional M1 uses PIO0. One-way X4 packs GP7–9 and GP10–13 separately.

For this harness only the RP2350 firmware changes. Build with
`pio run -e pico-m1-gp13` or select the matching CI profile. With propulsion
isolated and the controller disarmed, connect the Pico's own USB in BOOTSEL
mode. Verify the target identity and back up its flash. Use the matching
manifest to check the UF2 SHA-256, load that UF2 onto the Pico 2 and verify
the returned Pico build identity and fresh M1–M7 telemetry before use.
The ESP32 USB port cannot load this image. For rollback restore the standard
Pico image and the GP6 harness together. Leave the ESP32, ESCs, frame and
direction parameters unchanged.

The Pico uses the commit pinned in platformio.ini from Compasless/srot-esc-flasher.
During USB maintenance the library feeds the 250 ms Pico watchdog on elapsed
20 ms intervals during long waits and bulk transfers. USB reply waits are
bounded and apply only during maintenance.
A valid MSP_SET_PASSTHROUGH on USB requires the seven-output mask and fresh
disarmed ESP32 commands without a beacon request. The transition stops both
PIO blocks and takes precedence over all DShot output. The UART core withdraws
telemetry and emits an unavailable identity. The existing pre-arm gates report
`Pico firmware update needed` or `thruster link down`, even with ARMING_CHECK=0.
Entry waits 550 ms for old telemetry to expire before acknowledging. A lost
admission, InterfaceExit or hardware reset restarts the Pico. Commands queued
during maintenance cannot resume. The standard build routes only GP6 through GP12 to 4-way.
M8 stays idle. Use props-off bench conditions and disconnect ESC supply before
changing any connections. A CDC disconnect alone does not restore DShot.
