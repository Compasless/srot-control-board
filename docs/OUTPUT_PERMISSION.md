# Output permission and the alternate RMT build

This is a review proposal following board PR75. It implements the output-liveness
part of that proposal with elapsed-time admission and a disarm-before-rearm latch.
PR75's other sensor, command and maneuver changes remain independent review work.

## What gives an output permission

`Task_ControlLoop` publishes `output_valid`, `output_stamp_ms` and `output_seq`
under the same thruster mutex as its DShot payload, normalized demand and armed
state. Reading a demand, transmitting it to the Pico or receiving telemetry never
refreshes this producer timestamp. The timestamp may legitimately be zero at boot;
the separate validity flag distinguishes an unpublished value.

The calibration follow-up for Mongla issue #525 also requires a complete valid
motor-direction snapshot. A calibration-mutex miss retains the prior complete
snapshot, including every negative sign; it never invents positive polarity.
Before the first successful snapshot, or after a successful read of an invalid
sign, the publication is ineligible for output. The final permission gate then
inhibits armed idle and motor-test/tune payloads as well as ordinary mixer output.
This is software snapshot validity, not verification of physical wiring/polarity.
Run `python3 test/output_permission/run_calibration.py` to execute the actual
snapshot/publication excerpts plus mixer across all 256 sign patterns and both
parameter polarities, ten misses each, first-snapshot failure and invalid signs.

The output task also observes `ControlState::armed` through a separate lock attempt that
waits at most **two ticks** (`AUTHORITY_LOCK_WAIT_TICKS`). A producer with an old armed
input cannot override a freshly observed disarm. A short mutex miss may use the last
authority observation for at most the configured software age limit. No nested lock is
introduced.

The wait was zero until 2026-12-03, and on the bench board that refused every move.
`Task_ControlLoop` holds `mtx_control` for microseconds, but it runs on the same core at
the same priority as the output task, so a time slice can end inside its hold. Armed in
AUTO the two tasks phase-locked: every zero-wait attempt found the lock held for 21-40 ms,
past the age limit, so the latch fired on every entry to AUTO and every `SROT_MOVE` was
refused. A bounded wait lets the holder finish its hold; a holder that does not release
still times out, and the age limit stops output as before. The `authority_sliced` scenario
models this schedule and fails with a zero wait.

The stop message names the cause: `Output authority lost wW dD aA`, where `W` is a bit set
(1 unpublished, 2 demand stale, 4 authority stale, 8 armed demand under a disarmed
authority, 16 backend refusal) and `D` and `A` are the demand and authority ages in ms at
the fault. A `w8` once per disarm is expected: the disarm is observed before the producer
publishes its disarmed demand.

The default `CTRL_OUTPUT_MAX_AGE_MS=20` is an engineering admission policy. A
snapshot at exactly 20 ms is admitted; an older snapshot is refused at the next
execution of the output task. Under a synthetic 2 ms fixture, first refusal occurs
at 22 ms. That result is **not** a measured hardware stop-time guarantee. If the
output task is delayed for 200 ms, it refuses on its first subsequent execution;
counting another ten iterations would extend the stale-output window further.

When armed output loses producer freshness or arming authority, the task clears
every raw/RPM payload, requests disarmed output, and asserts the existing Pico
e-stop flag/line. The RMT path attempts zero commands. The fault is latched: a returning
producer that still says armed cannot restart thrust. Both a fresh disarmed demand
and a newly obtained disarmed authority observation after the fault are required
to clear the latch; a cached pre-fault disarm cannot clear it. A later
new arm is required to drive. The backend command/e-stop attempt precedes diagnostic
queue work. Status text reports loss and disarmed recovery through a best-effort
four-entry queue; it can be dropped and is not machine-readable applied-output
evidence or a physical-stop acknowledgement.

Normal disarm can briefly precede the control producer's matching publication.
The output task requests a stop and may report this permission disagreement; it
clears when the disarmed publication arrives. The policy intentionally prefers a
stop over the cached armed demand during that handoff.

## Scope and boundaries

No MAVLink command number, enum ordering, packed Pico frame or parameter default
is changed. This proposal does not establish a new behavior-revision capability
set: do not bump the firmware revision past the coordinated revision-15 proposal
without integrating and verifying that proposal's complete contract. The new
state fields are internal to the ESP32, not a new on-wire identity handshake.

The guard cannot execute while the output task itself is stalled. Pico command
timeout, hardware watchdog, ESC behavior and a separately qualified physical kill
remain necessary. It does not prove a coherent sensor/input snapshot, repair all
arming admission paths, validate GPIO electrical levels, prevent an RMT driver
call from blocking, measure thrust cessation, or qualify the seven-motor geometry.
RMT cold-start zero-frame initialization is already addressed by the recovered
revision-15 proposal and must accompany an RMT deployment.

## Build the actual RMT branch

```sh
PLATFORMIO_SETTING_ENABLE_TELEMETRY=no pio run -e esp32-rmt -j 2
```

`esp32-rmt` inherits the flight-controller toolchain and libraries, but explicitly
selects `THRUSTER_RMT`. The ordinary `esp32doit-devkit-v1` environment still selects
Pico. Invalid backend values fail preprocessing. The eight RMT output pins include
pins assigned to the Pico UART/e-stop in the default configuration; this build
must not be flashed to the Pico-wired vehicle without a separate hardware review.
All eight legacy RMT channels are occupied. Do not allocate another RMT camera
trigger channel by assuming the Pico-backend resource map also applies here.

### RMT readiness and failed submissions

IDF4.4.7 `rmt_write_items(..., false)` takes the prior transmission's semaphore
with `portMAX_DELAY` before starting new output. The false flag only skips its
completion wait after submission. The driver therefore polls **all eight**
channels using `rmt_wait_tx_done(channel, 0)` first. A busy channel refuses the
entire new batch before modifying buffers or submitting another armed frame.
This is bounded admission under the existing single-owner contract: only the
output task may submit to or reconfigure those channels, and the completion ISR
releases the semaphore. A second writer would invalidate that argument.

The driver returns readiness and submission errors to the caller. A refusal
latches output inhibition and reports `RMT output refused - disarm before re-arm`.
It does not claim that a stop frame was emitted. When readiness returns, only
zero commands can be retried until fresh disarmed state clears the permission
latch and a later arm occurs. A submission failure can occur after earlier
channels accepted their frame; this is not atomic eight-channel output or a
physical stop guarantee. Driver/interrupt loss and stop latency still need
hardware qualification. The Pico backend's transport is unchanged.

Run `python3 test/output_permission/run_rmt.py` for real-driver SDK-boundary tests,
and `run.py` for an additional busy/refused/recovery output-task schedule.

## Executed software checks

`python3 test/output_permission/run.py` compiles the real output-task translation
unit and runs ten deterministic schedules on Pico raw, Pico RPM and RMT. It checks
healthy progress, disarmed nonzero payload suppression, no publication, frozen
producer, demand/authority mutex misses, authoritative disarm, a long scheduler
gap, latched recovery and clock rollover. Direct production-class checks cover
20/21 ms producer and authority expiry across rollover, and reject a cached
pre-fault disarm as latch-reset evidence. The test I/O boundary never opens a
serial port or operates hardware. Mutation checks additionally remove expiry,
allow armed recovery and ignore authoritative disarm; each must be detected.

Before deployment, build the complete ESP32 image for both selected backends and
the coordinated recovered source set, then measure software/physical stop timing,
fault persistence and deliberate rearm under load on the assembled vehicle.
