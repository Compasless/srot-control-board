# Offline behavioral regressions

Run from the firmware root with Python 3 and a C++17 `g++` compiler:

```sh
python3 test/host/run_regressions.py
python3 test/host/run_regressions.py --case movement --case calibration_reports
python3 test/host/run_regressions.py --source /path/to/older/checkout --case dshot
```

The runner builds temporary executables. It does not open serial, network, GPIO,
flash, hardware or a vehicle. It uses the selected checkout's real source and
vendored MAVLink headers. The runner extracts complete production blocks when
the surrounding task/module depends on unrelated hardware services; it does not
rewrite the algorithm under test. New-interface cases need the revision-15 source
and may not compile against an older API.

| Case | Boundary exercised |
|---|---|
| attitude_frame | Actual BNO attitude decoder compared with an independent matrix basis transform across combined and large angles. Invalid quaternions retain the last attitude, and scaled/sign-reversed quaternions give the same orientation. |
| baro_zero | Actual sensor-task auto-zero block. Armed and contended snapshots defer, the committed zero rebases the existing sample without a second conversion, and the unsaved zero occurs once per boot. |
| autotune, autotune_icm | Actual relay state machine and controllers. Hysteresis, depth D ceiling, axis selection, dependent skips, partial acceptance, terminal zero output and rollback after cancellation or depth loss. |
| motor_tune / motor_tune_arati7 | Actual tuning state machine and flight output line, including direct duty, break-away confirmation without a rising stimulus, successful-result averages, per-cycle Pico integral units, frame output count and abort. |
| rpm_freshness | Actual UART poll and RPM publication blocks. Fresh eRPM flags survive a burst of telemetry, held values retain their sample stamp, and corrupt frames provide no sample. |
| velocity_receiver | Actual MAVLink camera receiver and publication blocks. Busy locks retain accepted samples, publication retries between reports, bursts coalesce to the latest sample and delayed publication preserves capture-time expiry. |
| pico_usb | Actual Pico diagnostic block. A full transmit FIFO causes no write, available capacity bounds every chunk, short writes retry and the complete eight-motor line survives backpressure. |
| companion_link | Actual heartbeat tracking, named identity/wildcards, disabled tracking, seen/lost, delayed receive ordering and clock wrap. |
| pico_health | Actual reboot and link-loss diagnostics reach queued critical notices with classified causes. |
| thruster_recovery | Actual SURFACE handoff and Pico output selection. Sequence correlation, lock retry, permission/identity gaps, abort, disarm, neutral readiness, raw/RPM paths and clock wrap. |
| arming / arming_rmt | Actual firmware pre-arm admission. Fresh Hall power cut refuses with invalid voltage, source expiry and unknown states are distinguished, and mutex, bench and mode checks remain exercised. |
| stunt | Actual spin controller across all axes and both rate signs. Oscillation and wrong-way motion cannot complete a turn, reversals undo progress, and abort/restart clears accumulated rotation. |
| rate_feedforward | Actual PID and STABILIZE/ACRO entry points. Feedforward saturation, unwind, allocation starvation, zero-FF compatibility and invalid-input state preservation. |
| depth_estimator | Actual depth controller with DEPTH_EST_W. Pool-sized pressure noise, a biased and vibrating accelerometer and jittered samples: the still-hull output chatter halves, the rate tracks truer, the bias is learnt, and without the ICM it is exactly the pressure path. |
| depth_filter | Actual depth controller. DEPTH_FLTE removes a single 4 cm pressure-sample step while a real depth change still drives heave; DEPTH_SLEW bounds every tick; both off by default and neither moves the steady output. |
| depth_carry | Actual depth controller on a heavy hull. An armed DEPTH_HOLD to AUTO switch keeps the integrator and the held target; the old reset sinks the hull, the kept controller does not. The decision table refuses disarmed, depth-invalid and other modes. |
| pid_limits | Actual PID and rate/depth entry points. Integral ceilings in output units across Ki values, gain changes, tightened/zero limits, effort transfers and zero-Ki clearing. |
| trim | Actual attitude/depth/feedforward modules: nonunit/zero Ki, signed transfers, clamps and current/next-cycle effort conservation. |
| dshot | Actual RMT driver: initial and repeated stop frames, valid bit timing/CRC, nonzero-to-stop and restart. |
| mission | Actual mission module and MAVLink: requester addressing, upload retries/order/peer/target checks, download, clear and errors. |
| second_board | Actual setup/loop: read faults, latched ON recovery, OFF-then-ON reset and unreadable boot under both output polarities. |
| espnow | Actual startup and decoder. WiFi/channel/power-save/init/callback errors fail admission, callback failure cleans up, delayed STA startup retains disabled sleep, and kill reasons and link expiry stay observable. |
| calibration_reports / calibration_reports_arati7 | Actual calibration/mixer/trim and report blocks. Active output counts, missing/failed writes, bounded lock budgets, completion output-clear retries, held terminal/start markers, sensor input guards, partial results and eight-slot direction reporting. |
| inbox | Actual inbox, dispatch block and params::set: bounded FIFO/full/expiry behavior and request arrival during an NVS transaction. |
| persistence | Actual parameter save and comms-service blocks with the calibration module. Armed requests perform no NVS I/O, latest per-key intent survives live tuning, busy locks retain requests, reset supersedes queued values and attempted write failures are reported. |
| movement | Actual movement and complete command/snapshot/publication/report blocks. Heartbeat lock lifetime, outcome/sequence correlation, depth timeout, retries, signed full relative turns across yaw wrap and shortest-path absolute turns. |
| parser | Actual MAVLink bridge and UART input. CRC failures, final-byte visibility, no duplicate counting, mixed peers, idle windows and saturated error count. |
| move_token | Actual command entry points, non-finite guard, MOVE case, reply helper, snapshot, move tracker and bridge with its LoRa tap: immediate rejection, requester-addressed token-less replies, system/component target gates, non-finite and invalid tokens, a late ACK after the next request from the same recipient, two recipients, COMMAND_INT, the detail byte, the queue-cancel reply and the capability over LoRa. |
| disarm | Actual publisher/backend/override blocks: disarm dominance, lock miss, armed test and expiry wrap. |
| channel_selectors | Actual command cases: fractional/huge/non-finite/range rejection before casts and valid edge actuator selection. |
| flare_order | Actual latch and complete command case: first receive time, identical retry across a mission boundary, new nonce, invalid order and clock wrap. |
| named_value | The actual `sendNamed`: a name shorter than ten characters is zero-padded on the wire and nothing after its terminator is read; ten characters use every byte; a longer one is cut at ten. |
| esc_diagnostics | Actual ESC-response reporting logic: idle channels are not called missing; only sustained commanded outputs are checked, the seen mask is sticky, and a later response loss is reported once. |
| leak_report | The LEAK named value and the SYS_STATUS enabled bit: dry and wet are said while the sensor is on, and nothing is said while `LEAK_EN` is off. |
| pico_stall | Actual Pico stall logic. Both DShot bands and boundaries, equal full-direction demands, continuous fresh RPM, expiry/recovery, warning duration, disarm, absent ESC and invalid measurement. |
| authority / authority_arati7 | Actual mixer, rate/depth controllers and flight mix lines. Delivered authority feeds anti-windup, low-pack limits preserve wrench direction in legacy and both Arati-7 priority policies, vertical previews follow legacy and CAD-frame signs/counts, missing/non-finite voltage holds while armed and clears while disarmed, and finite recovery stays filtered. |
| manual_control | Actual MANUAL_CONTROL admission and LoRa telemetry. System targets, single-sender expiry, held-button handover, lock misses, reordered/stale/future receipts, clock wrap, AUTO handoff and reported source identity. |
| manual_axes | The actual `MANUAL_CONTROL` mapping, through pack and decode: stick axes and gain unchanged, pitch (`s`) and roll (`t`) only when their extension bit is set, never scaled by the gain, clamped. |
| download_telemetry | Actual stream scheduler during a parameter download. VFR_HUD (depth), SYS_STATUS (baro and leak health), BATTERY_STATUS, SCALED_PRESSURE2, ATTITUDE and ESC_STATUS keep their rates while the GCS downloads the list; the normal path is unchanged. Issue #53. |
| heal_gate | Actual BNO085 self-heal block. A re-enable that blocks the bus for 300 ms is not repeated until 200 ms after it ENDED; the rate limit counted from its start re-fired on the next pass (issue #51). |
| analog_cadence | Actual sensor-task battery and leak cadence. Read every 100 ms of clock time, so a slow pass (300 ms here) still reads them; the old count of 50 passes gave none in 15 s. Fast passes keep 10 Hz. Issue #51, second half. |
| pca_health | The payload-servo extender verdict (drivers/pca9685_health.h). Three unanswered 1 Hz probes in a row make it unhealthy, one answer restores it, a long outage does not wrap the count. Issue #55, the healthy() part. The probe itself is an ACK on Wire1, bench only. |
| bias_carry | The leg estimator learns a 0.1 m/s2 accelerometer offset over 5 s. A new leg, started as fused_distance.h starts one, begins from the bias the last leg learnt, not zero. Issue arati-6xnn. |

The mutex shim can inject acquisition failure and rejects recursive acquisition.
It does not schedule FreeRTOS tasks. `portMUX` operations are inert in this
single-thread fixture; concurrency tests inject specific source-level interleavings
at I/O boundaries. NVS, I2C, UART/radio and GPIO are in-memory replacements. These
tests establish the checked software behavior, not task deadlines, real library
ABI compatibility, DShot waveform quality, radio reliability, pressure calibration,
motor direction or a safe vehicle response.

Build the three actual PlatformIO targets separately with their configured
toolchains before flashing. Then verify timing, sensor age, physical power-cut
polarity/recovery and wet control behavior on the actual hull. No such build,
flash or hardware execution is performed by this runner.

The `command-lineage` pull-request workflow runs this complete suite and compiles
the ESP32 Pico and RMT backends using PlatformIO 6.2.0. It records the checked
commit/tree, resolved packages, raw logs and image hashes, and retains ELF/BIN/map
artifacts. It verifies the selected backend's linked symbols and never flashes.
That workflow does not build the Pico or second-board images.

The Arati-7 motor-tune and authority variants exercise the production geometry
selector default and assert it is enabled. The authority variant checks the
legacy class-0 path before selecting class 3. Other legacy fixtures compile with
SROT_ENABLE_GEOMETRIC_FRAMES=0 explicitly.

The host runner also supports a native Windows g++ installation. It writes .exe
files there and applies the Unix core-dump limit on Unix hosts. Hardware I/O stays
inside the same deterministic shim boundaries.
