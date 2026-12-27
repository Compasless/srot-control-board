# Companion ↔ AUV Communications Reference (SROT)

**Integration naming:** A ROS workspace on the high-level compute is the companion
client. The general setup guide is [High-level Compute Integration](docs/HIGH_LEVEL_COMPUTE_INTEGRATION.md).
Document/package examples were generalized; command IDs, mode IDs, units, baud,
freshness rules and parameter semantics are unchanged. Existing tuning survives.

The complete contract the high-level compute (ROS 2 workspace) uses to command the SROT
flight controller (ESP32). Everything is **MAVLink 2**; nothing here needs a custom dialect — the
one custom verb (`SROT_MOVE`) rides inside a standard `COMMAND_LONG`.

The design goal: the high-level compute sends **intent** ("go forward 3 s at 50 %", "turn to 90°",
"dive to 2 m") and the ESP32 owns the **motion primitive** — timed translation, on-board
braking, heading/depth hold, smooth ramps and safety. RPM is feedback at the default settings;
the fast RPM loop and optional thrust/voltage compensation ship off. Timed motion does not
measure distance or hold horizontal position. See `ALGORITHMS.md` §11.1.
The companion does not duplicate the attitude/depth loops or the primitive's brake sequence.

---

## 1. Link / transport

| Property        | Value                                                        |
|-----------------|-------------------------------------------------------------|
| Protocol        | MAVLink 2                                                    |
| Physical        | ESP32 **UART0** (`Serial`, TX0/RX0) → BlueOS / companion     |
| Baud            | **115200** (`MAVLINK_BAUD`) by default                     |
| Vehicle sysid   | **1** (`MAV_SYSTEM_ID`)                                      |
| Autopilot compid| **1** = `MAV_COMP_ID_AUTOPILOT1` (`MAV_COMPONENT_ID`)        |
| GCS failsafe    | No GCS `HEARTBEAT` for **5 s** (`GCS_FAILSAFE_MS = 5000`) → failsafe (surface) |

The Arati propulsion build takes SROT_USB_BAUD_VALUE from its PlatformIO
monitor_speed. Set the SROT UART endpoint in mavlink-router to 115200.
For direct connections, set Arati's SROT_USB_BAUD or Bondor to 115200.
The isolated USB log and esp32-usb-1m profiles still use 1000000. Leave
Bondor at 115200 when using its separate USB-to-LoRa bridge. The Pico UART and
LoRa profile already have their own settings.

On the Arati propulsion profile, the detailed lock table is sent in
one five-second window per 30 seconds. ICM edge, skip, deferral, overrun,
restart, stall, maximum timing and raw axis diagnostics are limited to
one set per two seconds. Control readiness, reference, missed samples,
I/O errors, command acknowledgements, kill and pressure retain their cadence.
The isolated USB capture profile retains the detailed diagnostics.

Qualify the faster profile while disarmed on the actual USB adapter and
companion, using one port owner at a time. The September 10 bench measurement
for PR #17 counted 5,969 bytes/s at idle at 115200. Repeat the receive-rate
measurement and compare CRC errors, missing frames and heartbeat intervals at
both rates, including with the intended telemetry and uplink active. A port
opening successfully only confirms OS access. To roll back, use the standard
`esp32doit-devkit-v1` build and return the direct-USB host to 115200.

The companion must send its own `HEARTBEAT` at ≥1 Hz or the AUV trips the GCS failsafe. All commands
target `target_system = 1`, `target_component = 1` (or `0` = broadcast, also accepted).
Foreign command and PARAM_SET targets are ignored. SET_MODE checks its target
system. Immediate COMMAND_ACK replies, including token-less commands, carry the
requester's system/component in their target fields. Match the command and the
ACK target against the request source before consuming the result.


```python
from pymavlink import mavutil
m = mavutil.mavlink_connection('udpout:192.168.2.2:14550', source_system=255, source_component=190)
m.wait_heartbeat()                      # vehicle is sysid 1
# keep a heartbeat going in a background thread so the AUV doesn't failsafe:
#   m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID,0,0,0)
```

### AUTOTUNE results

The persistent REAL32 parameter `ATUNE_AXES` accepts integer masks 1-15.
Add roll 1, pitch 2, yaw 4 and depth 8. The default 15 selects all four.
The mask is latched at entry. An attitude axis includes rate and angle.
Parameter units and command IDs are unchanged. Refresh the parameter list
by name after upgrading. Existing stored gains are preserved.

Read STATUSTEXT for per-phase results. CLAMP means a term reached the
family limit or the 0.25-4 times start-value envelope. Zero terms stay zero. A failed rate skips its angle.
Independent phases can continue. Excessive measured amplitude ends the
run. Missing depth at entry excludes the depth phase, and depth-only
without pressure ends immediately. Disarm, mode exit, safety abort or
loss of previously valid depth before completion restores the gain snapshot.

`Autotune accepted N/M phases` counts eligible phases, including dependent
skips in M. Partial completion reports `Disarmed: partial autotune, check gains`.
No accepted phases means no save. Otherwise check for the separate Core-0
persistence result and read gains back after disarm. Progress 1.0 alone
does not indicate success.


### Sensor calibration admission and results

`MAV_CMD_PREFLIGHT_CALIBRATION` and `MAV_CMD_DO_START_MAG_CAL` require a
disarmed vehicle and an available calibration slot. The initial ACK confirms
admission. Use the reported outcome to decide whether calibration succeeded.
Gyro and levelling reject movement above 0.05 rad/s. Levelling also rejects
roll or pitch drift above 0.035 rad during sampling. Barometer zero requires
fresh, finite pressure. A sensor calibration commits its result and flags it
for persistence in the same state update that records success.

### Parameter and calibration persistence

Runtime flash saves require a confirmed disarmed state. PARAM_SET still applies
the live value and echoes PARAM_VALUE. Scalar requests received while armed or
with a busy control state retain the latest requested value per key for saving
after disarm. CAL_* values retain their calibration-save request. These queued
changes remain volatile until a completion message arrives.

`<NAME> live, flash save queued` reports a deferred parameter write. A bulk
PREFLIGHT_STORAGE write is ACKed on admission and reports `Params save queued
until disarmed` when deferred. Completion reports `Queued parameter writes saved`,
`Calibration saved + verified on flash` or `Params saved to flash` for the
corresponding operation. A failed attempt reports SAVE FAILED or the existing
single-parameter error and requires an explicit retry. Existing NVS values,
parameter units and wire command numbers are preserved.

Bondor's paired persistence-feedback change displays the queued bulk-save state.
Companion clients must preserve the distinction between a live echo, an accepted
save request and completed persistence.

### Disarmed distance-uplink qualification

The optional `esp32-vision-speed-bench` build reports samples from a direct-USB
`VISION_SPEED_ESTIMATE` (103) stream while the board is disarmed. It uses the
standard 115200 baud rate. For this test, use the exact companion ID configured
in `FS_GCS_SYSID` and `FS_GCS_COMPID`, commonly 255/191, with both fields nonzero.
Run the comparison with propulsion power disconnected. This build reports data
only. The control loop does not consume the samples.

The sender uses the board's clock for `usec`. The prototype accepts strictly
increasing captures less than 400 ms old, rejects future captures, and checks
that horizontal body FRD velocities and their positive variances are finite.
Absolute velocity is limited to 3 m/s per horizontal axis. The 400 ms window
matches the proposed DIST change and should be checked with the actual stream.

After the first packet, `NAMED_VALUE_INT` reports cumulative `VEL_OK` and
`VEL_REJ` counts. `DEBUG_VECT` named `VEL_BENCH` reports the latest newly
accepted sample at up to 5 Hz. Its `time_usec` is the original capture stamp,
`x` and `y` are forward and right velocity in m/s, and `z` is capture age
at receipt in milliseconds. Compare the sender and board logs, repeat with
delayed and reordered packets, and check that the accepted count stops when
the feed stops. Bench diagnostics pause during a parameter-list download.

---

### Experimental measured distance

The opt-in ICM-control build uses timestamped ICM acceleration and body
attitude from the same sample for prediction. The standard fused-distance
profile uses BNO085 acceleration. The same camera source admission, message
fields, units and terminal outcomes apply to both. ATTITUDE reports the active
control solution. SCALED_IMU2 retains the BNO085 source. The disarmed-only ICM
bench profile exposes ICM sensor-axis gyro (rad/s) and specific force (m/s²)
as named diagnostics, with sample and missed-edge counters.

The opt-in `esp32-arati7-fused-distance` build connects the variance-aware
estimator to DIST. It uses direct-USB camera velocity, gyro-derived heading
at camera capture, and fresh gravity-free BNO085 acceleration. The BNO085
linear-acceleration report is enabled at 25 Hz only in that build. The
controller predicts and holds the path in the heading frame established at
the start of the leg. The surrounding AUTO mode requires a valid pressure
sample for depth hold. Bottom clearance for optical-flow scale is a separate
companion measurement.

The fused build also advertises `FLOW_CAP = 1`. For that capability, message
103 carries an independent metric flow measurement whose source is the
configured companion system ID and `MAV_COMP_ID_CAMERA` (100). Publish body
FRD velocity in m/s, its positive horizontal variances, and the effective
camera capture time on the board boot clock. A companion odometry estimate
from the usual companion component is not accepted by the fused build.

DIST on this build requires active `FRAME_CLASS=3` or `4`, a fresh pressure/heading
solution and a valid camera capture within 250 ms. The controller can predict
through a short camera gap with fresh acceleration. It ends on attitude loss,
an excessive tilt or heading departure, capture age reaching 400 ms, or an
uncertain or excessive blind displacement. Settling requires recent camera
evidence, low velocity on both axes, and cross-track error under 5 cm.
The combined surge and sway demand is limited to the configured cruise
authority. Thrust-model coefficients remain disabled until measured on the
installed hull. Commission geometry, direction and the acceleration/flow signs
with propulsion isolated before measured-motion trials.


The `esp32-distance-test` profile advertises `DIST_CAP = 1` once per second
through USB and the LoRa bridge's MAVLink reply path. Velocity samples continue
to use direct companion USB. Send `SROT_MOVE` p1=10 only with live capability and the paired
Arati flow-qualified velocity sender. Start in armed DEPTH_HOLD. Use p2 for
signed metres (maximum magnitude 20), p3 for the positive velocity-reference
cap (maximum 0.5 m/s), p4=0 for surge or 1 for sway, and p5 for a positive
timeout in seconds (maximum 300). The standard firmware continues to accept
existing p1 values 0 through 9.

The distance controller holds starting yaw and integrates projected horizontal
velocity once per strictly ordered capture. It requires a stream with capture
gaps below 400 ms. A move succeeds after new captures stay within 3 cm of
target and below 3 cm/s for 400 ms. Distance timeout or loss of velocity drops
horizontal demand and retains the existing mode-safety precedence. The terminal
failure detail is 3 for velocity unavailable or stale. The path keeps the
existing sequence-bound completion and cancellation rules.

**A curve (rev 26, fused builds).** On a surge leg, p7 is the number of degrees the hull turns
through along the way, clockwise positive, and p2 is then the length along the arc (negative runs it
astern). The board moves its reference point along the arc and holds the hull on it with the camera,
so a current does not bend it. The leg ends REACHED at the arc's end and heading, or
fails as a straight leg does. DENIED: a turn on a sway leg, more than 360 degrees, or more than
45 deg/s at the asked speed (`|p7| * p3 / |p2|`). Before rev 26 the board ignored p7 and flew
straight, so do not send one to an older board.

**Timed legs in a current (rev 26, fused builds).** FWD, BACK, LEFT, RIGHT and ARC add the effort a
hold or a measured leg learnt against the current in the last 60 s, while the camera's velocity is fresh. They are
still timed: nothing closes them on a distance.

The velocity-only controller is a candidate for the rig. The historic #23
controller also used BNO acceleration, which still has a four-pose axis check
pending in the Arati evidence. This candidate needs measured stopping and
sign verification on the final installed frame before a water mission.

---

`FRAME_ACT` is a periodic `NAMED_VALUE_FLOAT` in the named-value stream. It
reports the allocator actually active since boot, including 0 for the legacy
matrix. `FRAME_CLASS` is the stored request, which takes effect at reboot only
when that firmware includes the geometric selector. Arati must use fresh
`FRAME_ACT` when checking the active geometry. Existing tuning survives and
this telemetry addition does not change allocator selection.

Behaviour revision 20 adds the owner's `FRAME_CLASS=4` stern-pusher Arati frame.
Set `FRAME_REVERSE=0`. Output order is M1 bow vertical CCW, M2 bow lateral CW,
M3 stern lateral CCW, M4 stern vertical CW, M5 stern axial CCW, M6 starboard
vertical CCW and M7 port vertical CW. M8 is disabled through both processors.
All four vertical outputs share heave. Body geometry uses X right, Y forward,
Z up, with roll mapped to My, pitch to Mx and right-yaw to negative Mz.
The existing wire velocity conventions apply. Frame 4 has a separate learned
motor-direction bank. Electrical thrust polarity requires physical qualification.
Signed RPM bank admission requires fresh direction evidence for active outputs,
and inactive wire slots are zeroed. Full CAD provenance and coordination are in
[the revision-20 drive contract](JETSON_COMMS.md#revision-20-arati-drive-contract).

## 2. Arm / disarm — `MAV_CMD_COMPONENT_ARM_DISARM` (400)

`param1` = `1` arm / `0` disarm. Arming runs the pre-arm checks; a rejection comes back as a
`STATUSTEXT` (`"PreArm: ..."`) and a `COMMAND_ACK` of `MAV_RESULT_FAILED`.

The output-permission proposal adds an independent final software gate: a stalled
control publication or lost arming authority stops both output backends and
latches the stop. A resumed armed producer does not restart the motors. Require
a fresh disarmed publication and authority observation, then a later new arm.
`Output authority lost - stop requested` and the subsequent disarmed-recovery
status are operator diagnostics, not an acknowledgement that a physical motor
has stopped. Host/Bondor should preserve the fault and deliberate recovery path;
see [OUTPUT_PERMISSION.md](docs/OUTPUT_PERMISSION.md). The software freshness
limit is not a measured physical stop-time guarantee or a new on-wire identity.

```python
m.mav.command_long_send(1,1, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,0, 1,0,0,0,0,0,0)  # arm
```

---

## 3. Flight mode — `MAV_CMD_DO_SET_MODE` (176)

`param1` = base mode (use `MAV_MODE_FLAG_CUSTOM_MODE_ENABLED` = 1), `param2` = **custom_mode**:

| custom_mode | Mode         | Notes                                             |
|-------------|--------------|---------------------------------------------------|
| 0           | STABILIZE    | attitude hold, manual depth                       |
| 1           | ACRO         | rate mode                                         |
| 2           | DEPTH_HOLD   | attitude + depth hold                             |
| 9           | SURFACE      | ascend / failsafe target                          |
| 16          | POS_HOLD     | depth hold + position held on the downward camera |
| 19          | MANUAL       | passthrough                                       |
| 20          | MOTOR_DETECT | thruster mapping/direction detect                 |
| 21          | AUTOTUNE     | control-loop PID relay tune                        |
| 22          | MOTOR_TUNE   | RPM-loop tune                                      |
| **23**      | **AUTO**     | **the movement mode — target for `SROT_MOVE`**    |

A `SROT_MOVE` command **auto-switches the vehicle into AUTO**, so you normally don't need to set the
mode yourself; do it explicitly only to pre-arm-hold in AUTO (station-keep) before the first move.

```python
m.set_mode(23)   # or command_long DO_SET_MODE with param1=1, param2=23
```

---

## 4. Direct teleop — `MANUAL_CONTROL` (still available)

`x` = forward, `y` = lateral, `z` = heave/throttle (**500 = neutral**), `r` = yaw. Range **±1000**
(`z` 0..1000). A pilot's four axes are scaled by the live gain; from behaviour revision 24 the
companion's (255/191) are taken as sent. Buttons map to ArduSub joystick functions (lights, relays,
arm). Use this for tele-op / manual override; it works in the manual/stabilize modes, not needed for
AUTO moves.

**Pitch and roll** are the message's extension axes, read only when the sender sets their bit
in `enabled_extensions`:

| field | bit | meaning |
|---|---|---|
| `s` | 0 (`0x01`) | pitch, ±1000; positive is nose up |
| `t` | 1 (`0x02`) | roll, ±1000; positive is starboard down |

In `STABILIZE` and `DEPTH_HOLD` the value is an **angle to hold**: `PILOT_EXPO`
shapes it like every stick, then ±1000 is `MAX_LEAN_RAD` (0.6 rad, about 34°). In `ACRO` it is a
rate and in `MANUAL` a raw torque. `JS_GAIN` does **not** scale these two axes: a gain button
must not change an angle a mission asked for. A sender that leaves a bit clear commands level
on that axis whatever `s` or `t` holds, so every existing sender behaves as before. Like the
other axes they fade to zero when frames stop (`MANUAL_FRESH_MS`), so an attitude is held only
while it is being asked for. `AUTO` moves and `SURFACE` hold level; they do not read these.

A board that reads them says so: `NAMED_VALUE_FLOAT` **`MC_EXT`**, once a second, value = the
bits it honours (3 = pitch and roll). Firmware without this message ignores `s` and `t`
silently, so wait for it before trusting a commanded attitude.

> ⚠ **`z` DEVIATES FROM THE MAVLink COMMON SPEC, DELIBERATELY — and the failure is
> silent and downward.** The published definition of `MANUAL_CONTROL.z` is
> *"Z-axis, normalized to the range [-1000,1000] … Positive values are positive
> thrust, negative values are negative thrust"* — i.e. **0 is neutral**
> ([mavlink.io, common.html#MANUAL_CONTROL](https://mavlink.io/en/messages/common.html#MANUAL_CONTROL)).
>
> This board uses **0..1000 with 500 neutral**, which is ArduSub's convention, not
> the spec's: `ArduSub/joystick.cpp` scales throttle with the comment *"Scale
> 0-1000 to 0-800 times gain"* and computes `throttleBase = 1500 - 500*throttleScale`,
> so `z = 500` is what lands on RC neutral. `onManualControl` matches it exactly —
> `constrain(mc.z, 0, 1000)` then `sp_throttle = (z - 500)/500`.
>
> **Consequence for anyone integrating a standard GCS:** a spec-literal sender
> transmitting `z = 0` for "no thrust" is commanding **full descent** here, and
> nothing in the link or the logs will say so — it is a valid value in range. The
> whole current fleet already agrees with this board (duburi_ws
> `srot_protocol.unit_to_mc_z`, and Bondor's `useGamepad.ts` idles at `z: 500`), so
> this is not a bug report; it is the sentence that stops the next integrator
> losing an afternoon, or a hull, to it.
>
> If you would rather converge on the spec later, the honest migration is to accept
> BOTH (treat `INT16_MAX` as invalid, negative as spec-style, 0..1000 as legacy)
> behind a parameter — not to flip the meaning of a value that already flies.

---

## 5. High-level moves — `MAV_CMD_SROT_MOVE` (31000) ★

One `COMMAND_LONG`, command id **31000**. Auto-enters AUTO and starts the primitive; a new command
**preempts** the running one — directly, with **no brake phase between them** (the acceleration
ramp smooths the hand-over). Send `stop` if you want the momentum nulled first. Braking, ramps,
heading- and depth-hold are all on the ESP32.

| param  | Meaning                                                                                   |
|--------|-------------------------------------------------------------------------------------------|
| **p1** | **type** (see table below)                                                                |
| **p2** | **primary**: duration_s (fwd/back/strafe/arc) · degrees (turn) · depth_m (dive) · count (style) |
| **p3** | **speed 0..1** (translation & arc forward) · **yaw rate deg/s** (turn) · *ignored for dive* |
| **p4** | **turn**: `0` relative / `1` absolute-shortest-path · **arc**: signed **yaw rate deg/s** (+right / −left) · else 0 |
| **p5** | **timeout_s** (safety cap; ESP32 brakes out if exceeded, `0` → 60 s default)               |
| p6     | **request token**, optional: a whole number `1..8388607` chosen by the requester, `0` = none. See *Request token* below. Anything else is `DENIED` |
| p7     | reserved (0)                                                                              |

### p1 — type codes

| p1 | Verb        | primary (p2)  | p3               | p4                    |
|----|-------------|---------------|------------------|-----------------------|
| 0  | **forward** | duration_s    | speed 0..1       | —                     |
| 1  | **back**    | duration_s    | speed 0..1       | —                     |
| 2  | **strafe L**| duration_s    | speed 0..1       | —                     |
| 3  | **strafe R**| duration_s    | speed 0..1       | —                     |
| 4  | **turn**    | degrees       | yaw rate deg/s (0 → `MOVE_YAW_RATE`) | 0 rel / 1 abs |
| 5  | **dive**    | depth_m       | *ignored* — rate is always `MOVE_DEPTH_RATE` | —  |
| 6  | **stop**    | —             | —                | —  (brakes along the outgoing leg's axis to null momentum) |
| 7  | **hold**    | seconds (0 = until timeout) | —  | —  (station-keep: zero translation, hold depth + heading) |
| 8  | **style**   | count of 360° rolls | —          | —  (always ROLL at 90°/s) |
| 9  | **arc**     | duration_s    | forward speed 0..1 | signed yaw rate deg/s |

> **Wire type vs internal enum.** p1 is the *wire* code above (0-based). The firmware stores
> `movement::Type = p1 + 1`, and **`MV_TYPE` reports that internal enum**, not p1. So a `forward`
> (p1 = 0) shows up as `MV_TYPE = 1`. Any p1 outside 0..9 is rejected with `MAV_RESULT_DENIED`.

**Turn modes:** relative (`p4=0`) turns ±`p2`° from the current heading; absolute (`p4=1`) drives to
heading `p2` (0–360°) taking the **shortest** direction — this is the same yaw you read on the BNO /
OLED, so "turn to 90°" lands where the display shows 90°.

Relative turns retain the requested direction across the ±180° yaw wrap.
A +270° relative request travels +270°, and ±360° performs one full revolution.
The existing ±360° admission bound applies. Both turn modes taper the yaw-rate
target near the destination and require the settled completion described below.

In distance-control builds, accepted velocity samples are handed to the control
state on the comms tick. A busy control lock retains the latest accepted sample
for retry with its original capture timestamp. Freshness still expires from that
capture time. The comms-owned receive counters count protocol admissions.

MOVE admission uses Arati's existing request envelope. Durations and timeouts
are 0–600 s, timed translation demand is 0–1, DIVE depth is 0–10 m,
and TURN targets are within ±360°. A TURN rate is 0 for the default or greater
than 1 and at most 360 deg/s. ARC rates are within ±360 deg/s. STYLE counts
are whole numbers 1–150, the number possible in 600 s at its fixed 90 deg/s.
Out-of-range requests return DENIED before changing the mode, command sequence,
or active move. Zero duration and the zero-timeout default retain their existing
meaning. DIST retains its tighter limits described above. The depth bound is
the request envelope and requires separately established hull operating limits.

**Distance repeatability.** At the end of a translation the ESP32 applies **reverse thrust scaled by
the cruise speed** to null momentum, so it stops in place rather than coasting.

Voltage independence is handled *outside* the attitude loop by two mechanisms — see
`docs/T200_PROFILE.md`:

| Mechanism | Param | Default | Note |
|---|---|---|---|
| Slow per-thruster RPM trim | `THR_TRIM_EN` | **0 (off)** | Learns a bounded gain from measured vs expected RPM. **Enable in water only** — a prop in air spins far faster for the same duty and would drive the gains to their clamps. |
| Battery-voltage feedforward | `MOT_BAT_V_MAX` | **0 (off)** | Needs calibrated *thruster* pack voltage over ESP-NOW from `env:second-board` or [srot_power_subsystem](https://github.com/Compasless/srot_power_subsystem). Select `PM2_SRC=2` and `ESPNOW_EN=0` (auto) or `1` (on), then set the pack's full-charge voltage. |

> ⚠️ **Both default OFF.** With neither enabled, "3 s @ 50 %" travels *less* distance on a flat
> pack than a full one. Budget for that in mission tuning, or turn one on. `MOT_BAT_V_MAX` is
> usually the better first move — it needs no water and no learning period, just the 2nd board
> broadcasting and `ESPNOW_EN = 1`.
>
> An earlier revision of this document claimed a closed-loop RPM controller provided this. It did —
> and it **oscillated**: an RPM setpoint inside the stabilisation loop made a 1° disturbance produce
> spin-up/stop/spin-up cycling. `THR_RPM_CLOSED_LOOP` is now **0** and RPM is deliberately out of the
> fast path. Do not turn it back on.

```python
CMD = 31000
def srot_move(m, t, primary=0.0, speed=0.0, mode=0.0, timeout=0.0):
    m.mav.command_long_send(1,1, CMD, 0, float(t), float(primary), float(speed),
                            float(mode), float(timeout), 0, 0)

srot_move(m, 0, primary=3.0, speed=0.5)              # forward 3 s @ 50 %
srot_move(m, 4, primary=90,  speed=45, mode=1)       # turn to absolute 90° at 45°/s (shortest)
srot_move(m, 4, primary=-30, speed=0,  mode=0)       # turn 30° left (relative, default rate)
srot_move(m, 5, primary=2.0, speed=0.2)              # smooth dive to 2.0 m at 0.2 m/s
srot_move(m, 9, primary=4.0, speed=0.4, mode=20)     # arc: forward 4 s @ 40 % turning +20°/s
srot_move(m, 8, primary=1)                           # one style maneuver
srot_move(m, 6)                                      # stop / brake now
```

### Feedback contract (drives the ROS Move action)

The board produces an explicit terminal outcome for each tracked move and retries
that terminal frame until the UART TX helper accepts it. Link delivery is not
acknowledged by the receiver. Clients still need a timeout and must treat missing
confirmation as unknown, rather than successful completion.

> This claim was **false between 2026-07-30 and 2026-08-01** and the companion team found it.
> A leak / low-battery / GCS-loss failsafe — or any operator mode change — displaced AUTO
> without ending the move, and because the `mv_*` publish was gated on AUTO, the ACK machine
> could never observe the transition: `IN_PROGRESS` at 3 Hz, indefinitely, in exactly the
> situations where the vehicle was already in trouble. Fixed by ending the move when AUTO is
> taken away and publishing `mv_*` unconditionally. See `AUDIT.md` R35.

For a `SROT_MOVE` ACK with `result = MAV_RESULT_ACCEPTED`, `result_param2 = 4`
confirms that the controller reached the target. The companion may accept the
subsequent armed handoff to DEPTH_HOLD or STABILIZE based on a fresh heartbeat.
For a `SROT_MOVE` ACK with `result = MAV_RESULT_FAILED`, `result_param2` gives
the board's reason. `1` means the move timed out before reaching its target.
`2` means AUTO did not start the move. A missing or zero detail means the
board reported a failure without a specific reason. The result still belongs
to the original addressed move, including when the board retries transmission.

#### Request token

`SROT_MOVE` param6 may carry a token: a whole number `1..8388607`
(`SROT_MOVE_TOKEN_MAX`) that the requester picks, new for each request. `0` means
no token, and the replies are then exactly as described above.

With a token, every `COMMAND_ACK` for that request has

```
result_param2 = (token << 8) | detail      detail = result_param2 & 0xFF
target_system, target_component = the requester
```

That covers the immediate result (including a refusal), the progress ACKs, the
terminal ACK, the `CANCELLED` a preempted request gets, and a queued request the
inbox cancels or lets expire. The token and the result are one frame, so USB and
the LoRa bridge deliver them together or not at all.

- The detail values keep their meaning and move to the low byte.
- A param6 that is not `0` and not a token (fractional, negative, too large) is
  `DENIED`. A non-finite param6 is refused with every other non-finite param,
  before the command is read. Neither reply carries a token.
- Two requesters may pick the same number; the address tells them apart.
- `MOVE_CAP` bit 0 says this firmware does this. A client that sends tokens to a
  board without it gets replies with no token and must not treat that as proof
  of anything. With it, a reply with no token does not answer a tokened request.
- `COMMAND_INT` carries the token in `y`.

- Immediately: `COMMAND_ACK(command=31000, result=MAV_RESULT_IN_PROGRESS)`.
- While running: `COMMAND_ACK(..., IN_PROGRESS, progress=0..99)` at **~3 Hz** (`progress` = percent),
  plus live `NAMED_VALUE_FLOAT`s (below).
- **Terminal — one of exactly these four:**

| Result | Meaning | Action outcome |
|---|---|---|
| `ACCEPTED`, progress 100 | Completed normally | **succeed** |
| `CANCELLED`, progress 0 | Preempted, explicitly cancelled, disarmed or displaced from AUTO | **abort** |
| `FAILED`, progress 0 | Timed out, or AUTO was refused and the move could not start | **abort** and check `STATUSTEXT` |
| `DENIED` (immediate, no `IN_PROGRESS` first) | Rejected at dispatch — bad type code, or **any non-finite parameter** | **reject** |

`MAV_RESULT_TEMPORARILY_REJECTED` means this admission attempt was refused, for
example because the control mutex could not be acquired. The command did not
start; a caller can retry according to its policy. It is not an IN_PROGRESS result.

After a completed or timed-out move, armed AUTO hands back pilot input in
DEPTH_HOLD with fresh depth or STABILIZE without it. The operator sees the
handoff in STATUSTEXT and the next heartbeat. A newer move, operator mode change
or failsafe takes precedence. The terminal ACK still identifies the move result.
The automatic handoff to DEPTH_HOLD keeps the active heading and depth targets.
Pilot axes take effect on the first input received after the handoff.

TURN completes after 300 ms within 0.03 rad of the target and 5 deg/s of zero
yaw rate. DIVE completes after 300 ms within 0.15 m of the target with a fresh
pressure-derived vertical speed under 0.08 m/s and the target ramp complete.
The original command deadline still applies through settlement.

Behaviour revision 15 binds a terminal outcome to `mv_done_seq`. Idle telemetry or
a missed state snapshot cannot establish success. DIVE timeout stops advancing the
old goal and only adopts measured depth when finite and fresh under the existing
barometer checks. `MV_STATE` phase values and command type numbers are unchanged.
The first accepted MOVE is retained before a new one can preempt it. A request
that arrives before the previous MOVE can be tracked receives a token-addressed
`TEMPORARILY_REJECTED` and may be retried. Repeating an active token leaves the
move and deadline intact. The board can replay its four most recent tokened
terminal results. See [movement results](docs/MOVEMENT_RESULTS.md).

Behaviour revision 16 identifies the signed ARC selector fix and the full signed
relative TURN controller. The integration baseline also includes AUTOTUNE gain
rollback, disarmed flash persistence, accepted camera-sample publication retry
and fresh Hall power-cut pre-arm refusal. Arati's native `move_arc` requires a
reported revision of at least 16. Runtime power-cut restoration safety remains
tracked in issue #41. Existing tuning and parameter defaults version 4 apply.

Behaviour revision 17 retains that baseline and stores the PID integral in
normalized output units. `ATC_RAT_*_IMAX` directly limits integral torque, and
zero disables it. Positive Ki changes preserve held effort. Zero Ki clears it.
Depth's integral heave ceiling is 1.0. Parameter values survive upgrade, so
existing tunes need wet requalification after the old Ki-times-IMAX ceiling is
removed. See PARAMETERS.md for compatibility and retained-ceiling settings.

Behaviour revision 18 adds explicit battery functions, AVIONICS for id 0 and
PROPULSION for id 1. `SYS_STATUS.voltage_battery` reports fresh propulsion voltage
or UINT16_MAX when unavailable. Its current remains unknown. Consume explicit
BATTERY_STATUS IDs when displaying separate packs. The paired ground bridge
reports both IDs before its propulsion summary and sends unknown pack sentinels
when unavailable. Its LoRa packet units and layout retain their definitions.

Behaviour revision 19 requires a fresh Pico protocol-2 identity and telemetry
before arming. Bidirectional operation requires the active frame's ESC mask.
Revision 20 requires paired Pico protocol 3. A CRC-covered active-output mask
follows the eight setpoints in each 23-byte command. Disabled channels emit
DShot 0 through raw, RPM idle, startup and beacon paths. Update both processors.
Known stalls and neutral startup refuse arming. A Pico loss/reboot fails the
active move and latches SURFACE, as selected by the operator. Recovery waits for
a sequence-matched newly computed SURFACE demand and a fresh compatible link,
then holds neutral for 400 ms. The Pico independently qualifies continuous
neutral at its actual output, including disarmed time. Kill inhibition and
safety-monitor disarm retain precedence. Protocol-2 TL_ST_STARTING is 0x20.
Command, telemetry and config packet layouts are unchanged. Deploy the matched
Hengla/Pico build pair and mirror this baseline in Arati before wet acceptance.

A tumble / leak / over-angle safety abort disarms and ends the stream.

```python
TERMINAL = {mavutil.mavlink.MAV_RESULT_ACCEPTED,
            mavutil.mavlink.MAV_RESULT_CANCELLED,
            mavutil.mavlink.MAV_RESULT_FAILED,
            mavutil.mavlink.MAV_RESULT_DENIED}
while True:
    ack = m.recv_match(type='COMMAND_ACK', blocking=True, timeout=5)
    if ack and ack.command == 31000:
        if ack.result in TERMINAL: break          # resolve the action on ANY of these
        # IN_PROGRESS → ack.progress = percent complete → publish as action feedback
```

> **Do not treat `ACCEPTED` as the only exit**, which the previous version of this example did.
> Three hang paths were fixed on 2026-07-30 and each maps to one of the rows above: a move that
> completed during a parameter download never sent its terminal ACK at all; a **preempted** move was
> never resolved (and preemption is the documented way to interrupt one); and a move commanded with
> no depth sensor fitted never started, so nothing ever resolved it. Any client that only waits for
> `ACCEPTED` will still hang on the last three rows. See `AUDIT.md` B1 / R9.
>
> **`DENIED` on non-finite parameters** is new and blanket: every `COMMAND_LONG` param is checked, so
> an uninitialised or `float('nan')` field in a `Move` goal now gets a clean rejection instead of
> being silently accepted (it previously reached the ESCs as an undefined DShot value — `AUDIT.md` R5).

---

## 6. Telemetry to read

| Message               | Use                                                                    |
|-----------------------|------------------------------------------------------------------------|
| `HEARTBEAT`           | armed state, `custom_mode` (confirm AUTO=23), liveness                  |
| `ATTITUDE`            | roll/pitch/**yaw** — yaw is the heading for absolute turns (radians)    |
| `VFR_HUD` / `SCALED_PRESSURE` | depth (m) and pressure                                         |
| `SYS_STATUS` / `BATTERY_STATUS` | pack voltage, current                                        |
| `ESC_STATUS`          | per-thruster **RPM** (the feedback the braking relies on)              |
| `STATUSTEXT`          | pre-arm results, faults, cal, aborts (`"Abort: ..."`)                  |
| `NAMED_VALUE_FLOAT`   | move + vehicle scalars (below)                                         |

### Rates, and the one trap

| Message | Rate | Units / notes |
|---|---|---|
| `HEARTBEAT` | 1 Hz | `custom_mode` = FlightMode |
| `SYS_STATUS` | 2 Hz | health bits now reflect real IMU/depth validity |
| `ATTITUDE` | 10 Hz | **radians**, rad/s |
| `SCALED_IMU2` | 10 Hz | mg · mrad/s · mgauss |
| `SCALED_PRESSURE2` | 5 Hz | mbar |
| `VFR_HUD` | 5 Hz | **`alt = −depth`**, heading °, throttle % |
| `BATTERY_STATUS` | 1 Hz | id 0 = PM1 (electronics), id 1 = PM2 (thrusters) — see note |
| `POWER_STATUS` | 1 Hz | |
| `ESC_STATUS` | 5 Hz | two messages, `index` 0 and 4; **RPM only** (voltage/current are 0) |
| `NAMED_VALUE_FLOAT` | 2 Hz | see table below |
| `STK_*`, `HEAP` | 0.5 Hz | task stack high-water + free heap (diagnostics) |

> ⚠️ **During a parameter download most telemetry is throttled**, so the download completes fast
> and does not starve the reliable `PARAM_VALUE` sends. It lasts ~10-15 s for **227** params/cal
> keys.
>
> **Still sent** (anything a *mission* depends on): `HEARTBEAT`, `ATTITUDE`, `ESC_STATUS` /
> `ESC_TELEMETRY_*`, and the `SROT_MOVE` progress + terminal ACKs.
> **Suppressed** (anything only a human reads): `SYS_STATUS`, `VFR_HUD`, `SCALED_IMU2`,
> `SCALED_PRESSURE2`, `BATTERY_STATUS`, `POWER_STATUS`, `NAMED_VALUE_FLOAT`.
>
> `ATTITUDE` was added to the exempt list on 2026-08-01: it is the companion's control-loop
> input, and a 10-15 s hole in it because an operator opened a Setup tab is not acceptable
> mid-mission. Depth (`VFR_HUD`) is still suppressed — if you need it during a download, raise
> its rate is not enough; avoid the download instead.

> **Battery note:** `BATTERY_STATUS` id 0 is the **SBC/electronics** pack (local ADC); id 1 is the
> **thruster** pack, which arrives over ESP-NOW from `env:second-board` or the ESP32-C3
> [srot_power_subsystem](https://github.com/Compasless/srot_power_subsystem). id 1 is
> emitted **only while that link is fresh** — it is absent, never held at a stale value, so treat
> "no id 1 for >2 s" as no data rather than as the last voltage you saw. It is also silent unless
> ESP-NOW is enabled: `ESPNOW_EN=0` automatically starts it with `PM2_SRC=2`, `1` forces it
> on, and `-1` forces it off. Both packs are trimmed by `PM1_VMULT` / `PM2_VMULT` before reporting.

The C3 power subsystem uses the existing six-byte `shared/espnow_proto.h` packet:
magic `0x53`, one-byte kill flag (0 live, 1 power cut), and little-endian float32
thruster-pack volts. It broadcasts on channel 1 at 4 Hz; the receiver expires
data after 2000 ms. It keeps reporting the kill flag with 0 V when its voltage
input is invalid; 0 V means no battery measurement and disables battery
compensation/low-voltage checks. With `ARMING_CHECK=1`, a fresh asserted kill
refuses arming with `PreArm: thruster power cut`, including when voltage is 0 V.
An expired or unavailable kill source is UNKNOWN and refuses ordinary arming with
`PreArm: thruster power state unknown`. `ARMING_CHECK=0` is the explicit bench
override for UNKNOWN, while a fresh asserted kill always refuses arming. If the
source becomes asserted or UNKNOWN while armed, SROT cancels automatic control,
resets its controllers, and latches the final output gate. A later CLEAR report
does not release it. The board must be disarmed and deliberately re-armed, and
reports `Thruster power restored - disarm to re-arm` when power telemetry returns.
The C3's local Hall switch and MOSFET perform the physical power cut. Use only one
power-board sender at a time to prevent interleaved readings. No wire constants,
parameter units or existing receiver tuning change; calibrate the C3 divider
and verify `PM2_VMULT`/low-battery thresholds before relying on its voltage.

### Sign conventions — read this before you write a controller

Getting one of these backwards produces a vehicle that dives when told to surface, so they
are spelled out rather than left to inference.

| Quantity | Convention | Where |
|---|---|---|
| **Depth (internal)** | **Positive DOWN**, metres below the surface reference. 0 = surface. | `bar30.h` `depth_m`, `MS5837::getDepth()` |
| **Heave / throttle sign** | **Positive = UP.** `throttle +1` maps to `−1` on the vertical motors, and a positive *motor* command pushes the vehicle *down* — two negatives. Getting this backwards is not hypothetical: the depth PID had it inverted until 2026-07-30, which made the **SURFACE failsafe drive the vehicle down**. See `AUDIT.md` R1 and the worked sign chain in `ALGORITHMS.md` §4. | `mixer.cpp`, `docs/THRUSTER_MAP.md` |
| **Depth (on the wire)** | **`VFR_HUD.alt = −depth`** → *negative* underwater, because MAVLink `alt` is an **altitude**. 3 m deep reports `alt = −3.0`. | `mav_stream.cpp` |
| **Depth setpoint** | `SROT_MOVE` DIVE `p2` is a **positive depth in metres**, admitted within 0–10 m. | `mav_commands.cpp`, `movement.cpp` |
| **Heave / throttle stick** | **Positive = UP = ascend = depth decreases.** `MANUAL_CONTROL.z` is 0..1000 with **500 = neutral**, so `z > 500` ascends. | `mav_commands.cpp` |
| **Yaw** | **Radians, −π..+π**, +ve = **clockwise seen from above** (standard aerospace right-hand-down). | `ATTITUDE.yaw` |
| **Yaw reference** | Arbitrary zero, drifts ~0.5–3 °/min. Absolute only when the boot alignment locked (`YAW_REF` 2; `MAG_YAW_REF = 1`, the default, and a calibrated compass; see PARAMETERS.md). Absolute `TURN` (`p4 = 1`) is only meaningful with it on. | `yaw_ref.cpp` |
| **Roll / pitch** | Radians; +roll = starboard down, +pitch = nose up. `CAL_LVL_R/P` mounting trim is already subtracted. | `task_sensor_read.cpp` |
| **Surge / sway** | `MANUAL_CONTROL.x` +ve = **forward**, `.y` +ve = **starboard** (right). Both ±1000. | `mav_commands.cpp` |
| **RPM** | `ESC_STATUS.rpm` is **signed** — negative means the thruster is running in reverse. | `mav_stream.cpp` |

The BNO relative game quaternion uses the same body basis as the gyro before
Euler conversion, including at large and combined angles. Stored quaternions
describe that normalized attitude before level trim and magnetic yaw alignment.
From rev 25 every vector in `SCALED_IMU2` is in the body frame (X forward, Y starboard,
Z down): at rest and level `zacc` reads -1000 mg. Up to rev 24 gravity and the magnetic
field were in the BNO's own axes (level: `zacc` +1000), while the linear acceleration added
to gravity was in the body frame.
Recheck level calibration and installed axis signs after deploying the corrected
mount transform. Parameter units and stored tuning values survive this update.

### Motor-tune measurements

MOTOR_TUNE characterizes ESC duty directly on the selected frame's installed
outputs. Spin-up uses 0.005 duty steps every 150 ms and holds the first spinning
level during confirmation. Spin, feedforward and PI results have separate valid
sample counts. A failed phase retains that parameter's previous value. Its
STATUSTEXT reports the measured counts, with WARNING for partial results.
Each active motor requires a decoded eRPM sample within 50 ms. Missing or stale
RPM stops the tune with zero duty, requests disarm and reports
`Disarmed: motor tune RPM data lost`. An interrupted run applies no accumulated
measurements.
`RPM_KI` uses the existing per-output-cycle unit at the Pico's 500 µs cadence.
Existing saved values survive, and a new measurement is required to replace an
earlier inflated spin floor or integral gain. Dynamic idle is controlled by the
operator's `RPM_IDLE` setting.

### Heading during moves — what the board guarantees

In every stabilized mode (`STABILIZE`, `DEPTH_HOLD`, `AUTO`) the board **holds heading
whenever the yaw demand is centred**. Concretely:

- Heading is captured **on arm** (and on every mode change).
- Every `SROT_MOVE` translate leg — `FWD`, `BACK`, `LEFT`, `RIGHT`, plus `HOLD`, `STOP` and
  `DIVE` — **locks the heading it started with** and tracks it for the whole leg, including
  the braking phase. A companion does **not** need its own heading loop for straight lines.
- A completed `TURN` locks the heading it was **commanded** to reach, not wherever the
  completion threshold stopped — so a sequence of turns does not accumulate error.
- `ARC` drives a signed yaw-rate target directly. `TURN` uses a yaw-rate
  ceiling and slows as its heading error closes. Both use the rate controller
  without joystick shaping and respect the limit set by `PILOT_YAW_RATE`.
- A yaw command (stick or `TURN`) always **overrides** the lock and the new heading becomes
  the held one on release.

`MANUAL` (mode 19) is raw passthrough with **no stabilization at all** — no heading hold, no
attitude hold. It is the escape hatch, not a driving mode. Fly `STABILIZE`.

### Named values, packed

A `NAMED_VALUE_FLOAT` is 30 bytes for a 4-byte number. In the pool logs of 2026-12-18 they took
about 43 % of the 115200 link. A listener that can read the packed form asks for it with
`SET_MESSAGE_INTERVAL` on message 385 (`TUNNEL`), any interval above zero. Zero or less turns it
off. `GET_MESSAGE_INTERVAL` tells which form is running. A firmware without it answers `DENIED`
and keeps sending plain values, and so does this one until it is asked.

| `payload_type` | Payload, little-endian |
|---|---|
| `0xA702` names | epoch `u16`, first number `u8`, then names, each ended by a zero byte |
| `0xA701` values | epoch `u16`, board time in ms `u32`, then number `u8` and value `f32` for each |

- The board tells the names; no table is shared between the repositories. The epoch is random
  at each boot. When it changes, forget every name.
- A value goes plain until the frame with its name has been sent, so read both forms.
- The names repeat, one frame a second. A listener that meets a number it cannot name asks
  again with the same command and gets them all.
- Every listener on the link gets the packed form once one of them has asked. It ends 5 s after
  the last request if there is no companion heartbeat, or when that heartbeat is lost.
- The LoRa radio still gets plain values.

While packed names are on, the 5 s timing window goes packed too (`NAV_TIMING`), trace or no
trace: its 163 names do not fit in the table of 200.

The host's reader is `arati_control/fc/packed_names.py`; its test compiles
`src/comms/packed_names.h` and reads what it makes.

### `NAMED_VALUE_FLOAT` names

| name       | Meaning                                                             |
|------------|---------------------------------------------------------------------|
| `MV_STATE` | movement phase: 0 idle · 1 cruise · 2 brake · 3 turn · 4 dive · 5 style · **6 hold** · **7 done** |
| `MV_PROG`  | move progress 0..1                                                   |
| `NV_DROP`  | named values dropped since boot because the link had no room for them within 400 ms. Vehicle image only |
| `MOVE_CAP` | once a second, bit flags for what `SROT_MOVE` does here. Bit 0 (`1`): request tokens. Also relayed over LoRa |
| `MV_TYPE`  | active `movement::Type` (1 fwd … 10 arc; 0 = idle)                  |
| `LEAK`     | leak detected (1/0)                                                  |
| `WTEMP`    | water temp °C                                                       |
| `CURR`     | main battery current A (**always 0** — no current sensor fitted)     |
| `KILL`     | kill-switch (1/0)                                                   |
| `ICM_LOST` | ICM builds: times since boot the fused attitude became unusable (the control loop disarms on it). `ICM_CTL_LO` also counts every BNO tilt pause, which motion makes by design |
| `HULL_KPA` | the hull's own air pressure, absolute kPa, from the power board's BME280 over ESP-NOW; absent while stale or with ESP-NOW off, never 0 |
| `HULL_DKPA`| `HULL_KPA` less the stored ambient `HULL_REF_KPA`, kPa (positive: the hull holds more than it did at the dock); absent until a valid reference is set |
| `DTRIM_LRN`   | the depth cascade's learned hold trim, heave output (positive ascends); `DEPTH_TRIM` until a still hold teaches it. Sent while the loop runs with `DEPTH_VEL_MAX` > 0 |
| `ICM_BTRK` | ICM builds: deg/s the tracked gyro bias has moved from its disarmed seed (`ICM_BIAS_TAU` > 0). It follows the BNO reference in every axis; bounded at 1.15 deg/s |
| `ESPN_GAPS`| power-board kill frames that arrived more than two send periods (500 ms) after the last, since boot; sent while ESP-NOW is on |
| `ESPN_GAPMS`| the longest silence between two kill frames since boot, ms |
| `GAIN`     | live pilot gain 0.1..1.0 (gain buttons change it; not applied to 255/191 from rev 24) |
| `STUNT_PRG`| stunt / autotune / motor-tune progress 0..1                          |
| `ATUNE`    | autotune active (1/0)                                                |
| `MIX_SAT_H`| the least of the yaw demand the thrust allocation delivered since the last line: 1 = all of it, 0.667 = a third was scaled away because yaw shares its thrusters with surge and sway |
| `MIX_SAT_V`| the same for the worst of roll, pitch and heave                       |
| `BAT_COMP` | the pack fraction thrust is compensated for, V/`MOT_BAT_V_MAX`: 0 = compensation off (not configured, or no thruster-pack voltage has arrived). While armed it holds its last value through a lost voltage source. On a low pack the allocation stops at what the pack can deliver, and that cut is in `MIX_SAT_H`/`MIX_SAT_V` |
| `ESC_PRES` | bitmask of ESC outputs that have returned bidirectional DShot telemetry at least once since boot; bit 0 is output 1. This is sticky evidence, not a current-response mask. |
| `MIX_VERT` | raw output of the first vertical thruster in the disarmed full-ASCEND mixer preview; legacy class 0 is negative, geometric frames follow their CAD axis signs |
| `MIX_VSGN` | number of vertical thrusters whose preview output points up; compare with `MIX_ZNUM` |
| `MIX_ZSUM` | sum of vertical preview outputs projected onto each thruster's vehicle-up axis; positive means ASCEND |
| `MIX_ZNUM` | vertical-axis thruster count from the active frame, or four for legacy class 0 |

Non-finite voltage uses the missing-source rule. A disarmed update clears the
held fraction, and a later finite reading initializes or resumes its filter.
Non-finite compensation voltage bounds disable compensation.

The four `MIX_*` vertical values come from a pure full-ASCEND mixer preview. They
describe the active allocation's signs and geometry, not ESC wiring or measured
vehicle motion. On the seven-thruster frame, `MIX_ZNUM` is four even though the
vertical outputs are channels 3, 4, 6 and 7.

ESC response warnings wait until a channel has carried at least 0.1 normalized
output continuously for 500 ms. A quiet motor at arm is not reported as missing.
The first missing response is WARNING; a channel previously seen on `ESC_PRES`
that then stops responding under command is ERROR.

### Navigation task and I²C0 timing

ICM builds stream a diagnostic window every five seconds over USB as
`NAMED_VALUE_FLOAT`. Group fields by the common window end `time_boot_ms`.
`NAV_WIN` gives its actual duration in ms, including any parameter-download
pause. Discard partial or missing fields after 2.5 s. The stream respects
the named-value enable and goes out only while at most 60 bytes wait in the TX buffer (`linkQuiet()`).

Each device has the following fields, prefixed with `BNO_` (0x4A or 0x4B),
`ICM_` (0x68) or `BAR_` (0x76).

| Suffix | Meaning within this window |
| --- | --- |
| `TXN` | Completed master commands, including NACKs and timeouts |
| `MAXUS` | Longest elapsed command in µs, including bus wait and scheduling |
| `P99US` | Nearest-rank p99 upper bound in µs, 250 µs bins through 10 ms, observed maximum above 10 ms |
| `NACK`, `TO` | Negative acknowledgements and driver timeouts |
| `DEF` | Driver admission refusals before a transfer started, excluded from TXN and durations |
| `CLR` | Driver bus recoveries during the request, including before admission |

Without completed commands both durations are NaN. The counters describe
requests made to each device. A reset while processing a request does not
identify which device held the bus. `ICM_BNO` and `ICM_BARO` remain the
since-boot maxima in **ms** for entire driver polls, including any restart.

`SNS_N`, `CTL_N` and `DSH_N` count completed SensorRead, Control and DShot
loops. The same prefixes with `_OVR` count passes strictly past the next
release tick. Earlier builds through 9ebfe40 also counted equality.
`CTL_SKIP` and `DSH_SKIP` count passes for which the scheduled sleep could
no longer block, including exactly due deadlines. Both loops block for one
tick in that case and start the next schedule from the actual wake time.
`SNS_STEP` samples the sensor task phase and
`SNS_MS` gives elapsed ms in that phase at window close. Phase 0 is startup,
1 snapshot, 2 BNO, 3 pressure, 4 analog inputs, 5 calibration, 6 publication
and 7 sleep. A long phase with zero completions and a running ICM narrows
the investigation. It cannot distinguish a preempted task from a blocked
one by itself. No diagnostic changes the validity of an input or command.

`CTL_IN_US`, `CTL_PRE_US`, `CTL_PID_US` and `CTL_OUT_US` are average
wall times per control pass in microseconds for input snapshots, preparation
and safety checks, computeDemands (including movement and controllers), and
remaining work including mixing and publication. They include preemption
and wait time. They do not measure exclusive CPU cycles.

For nonblocking MAVLink TX attempts, `TX_LOW` is the minimum estimated
remaining UART queue space in bytes at admission. `TX_NAM_B` and `TX_OTH_B`
count admitted named-value and other bytes. `TX_DROP` counts rejected frames,
including `TX_HB_DRP` heartbeats. Reliable command replies use a separate path.
ICM builds pace bulk named diagnostics at up to four frames per 10 ms pass
with a 512-byte reserve. Values retain their snapshot time and expire after
400 ms or on replacement. KILL, KILL_FAULT, KILL_ST, KILL_INH, ICM_CTRL, ICM_REF and
FRAME_ACT remain immediate.

After bias seeding, each new aligned BNO reference is classified once.
`REF_OLD` counts ages above 35 ms, `REF_HIST` missing alignment history,
`REF_GRAV` force or gravity disagreement, `REF_RATE` excessive transverse
rate, `REF_ERR` excessive tilt error and `REF_OK` accepted corrections.
`REF_LOCK` counts failed one-tick publication takes. `REF_P99US` (1 ms bin
upper edge) and `REF_MAXUS` measure receipt-to-ICM-edge age of accepted
corrections. `REF_GAPUS` is the longest completed interval between accepted
corrections. It crosses window boundaries and cannot measure an ongoing gap.

UART2 diagnostics in the same window count accepted identities (`PIC_ID_OK`),
rejected identity contents or timing (`PIC_ID_BAD`), identity CRC failures
(`PIC_ID_CRC`), accepted primary telemetry (`PIC_TLM_N`) and telemetry
and RPM CRC failures (`PIC_TL_CRC`, `PIC_RP_CRC`). `PIC_RESCAN` counts
failed candidates rescanned and `PIC_RX_OVF` counts UART FIFO or ring
buffer overflow events. A missing frame or
unrecognized header need not increase any CRC counter.

A missing PIC_SCHEMA during an already qualified run indicates missing
build reports. It does not alone establish a telemetry outage. The ESP32
requests a 5 Hz identity retry via optional command flag 0x20 until a fresh
report arrives. Earlier protocol 3 Picos ignore this bit and repeat at 1 Hz.
Pre-arm still checks the actual receipt timestamp. Reboot or loss of primary
telemetry invalidates the identity immediately on detection.

### AUTO control timing

The five-second window measures entry to a new MOVE (`A_ADM`), the
movement update (`A_MOV`), heading lock and attitude control (`A_ATT`),
the depth target and controller (`A_DEP`), and mixer allocation (`A_MIX`).
Append `_N` for count, `_US` for mean microseconds and `_MAX` for peak
microseconds. A section with no calls reports zero count and NaN timings.
These are wall times including preemption. The input snapshot at L02 reads
depth before any AUTO calculations. Its cost is separate from the depth PID.

During AUTO, `A_N` counts demand computations. `A_ICM_N`, `A_SNS_N` and
`A_DSH_N` count computations spanning another pass start by each flight
task. `A_ALONE_N` counts runs with no such edge. `A_ALONE_US` and
`A_OTHER_US` give mean elapsed times for those groups, `A_MIN_US` the
minimum over all runs. `A_CYCLES` is mean elapsed core cycles at `CPU_MHZ`.
Cycles include interrupts and other work. These markers cannot count every
context switch, e.g. a peer resuming an existing pass.

In each ICM window, `BAR_PUB_N` counts pressure conversions published
to shared state. `BAR_GAP_MS` measures the longest completed interval
between publications, including one that crosses the window boundary.
`BAR_AGE_MS` gives the maximum time from the pressure conversion midpoint
to publication. Both are NaN for an empty window. A series of pressure
frames may repeat a sample, so check these alongside SCALED_PRESSURE2.

### Control publication timing

The ICM timing window also reports `PUB_N` (completed output snapshot writes,
including disarmed writes) and `PUB_GAPUS` (longest completed interval in
microseconds, including an interval crossing the window boundary). A missing
interval yields NaN. Use the count to distinguish a stopped writer. A write
does not imply that the demand was valid or permitted. `IN_MAXUS`, `PRE_MAXUS`,
`PID_MAXUS` and `OUT_MAXUS` are maxima for the four existing wall-time phases.
Maxima need not describe the same iteration.

Each numbered lock site reports its longest acquisition attempt in microseconds
(`L01_US` through `L35_US`, including preemption and failed attempts) and
failure count (`L01_MISS` through `L35_MISS`). Zero can mean an unused site.
The third argument of each numbered StateLock is its site. ControlLoop uses
1–31, including 29 for publishing and 30 for the control status write.
DShot uses 32 for reading demand, 33 for authority, 34 for feedback and
35 for direction evidence. Compare publication and acquisition times before
attributing a stale demand to a producer or consumer. These measurements
change neither the mutex budgets nor the 20 ms output permission cutoff.

### ESC reply diagnostics

For the current presence check, read `count[0..3]` in both
`ESC_TELEMETRY_1_TO_4` and `ESC_TELEMETRY_5_TO_8` with a fresh Pico link.
Each bit-sized value is 1 for an active output with a valid reply in the last
500 ms. A stationary ESC can report zero RPM and still be present. `ESC_PRES`
retains earlier detections until the ESP32 restarts.

With both processors updated, the USB MAVLink stream also carries these
`NAMED_VALUE_FLOAT` values. Replace N with the physical output number 1–8.
All four measure driver poll outcomes per second, including while disarmed.

| Name | Meaning |
| --- | --- |
| `ESC_ERPMN` | Valid speed replies, including reports of zero speed |
| `ESC_EDTN` | Valid extended telemetry replies |
| `ESC_CRCN` | Replies the DShot decoder rejected, including checksum and invalid period errors |
| `ESC_NONEN` | Polls with no packet available |

With protocol 3 flag `0x40`, the paired Pico also sends an optional 36-byte
`AA 5B` schema 1 CRC16 frame after the matching counter window. Its uptime
must match that window exactly. Each field has a validity bitmap. Only the
last value actually received in that window on a present, active pin is sent.

| Name | Unit |
| --- | --- |
| `ESC_VN` | Volts in 0.25 V increments, only on ESCs that report supply voltage |
| `ESC_TEMPN` | ESC temperature in degrees Celsius |
| `ESC_STATN` | Raw EDT status byte, including zero for the enable acknowledgement |

Missing fields are unavailable. The [Bluejay 0.21.0 scheduler](https://github.com/bird-sanctuary/bluejay/blob/v0.21.0/src/Modules/Scheduler.asm)
has temperature and status frames but no supply voltage frame. Never infer
ESC voltage from a pack reading or a different ESC.

For example, a high `ESC_NONE1` with zero `ESC_ERPM1` and `ESC_EDT1` means
GP6 got no usable answers. A high `ESC_CRC1` points to decode errors. Neither
identifies a defective part by itself. Interpret these rates only on active
outputs. An inactive pin (M8 in frame 4) has its output disabled and a weak
pull-down. Each skipped slot contributes one `ESC_NONE` to preserve the
equal window totals across all eight channels. It contributes no speed,
extended telemetry, CRC failure or valid RPM sample. Its raw evidence has
age UINT32_MAX, zero flags and no direction.

The optional protocol 3 command flag `0x10` requests a CRC16-protected
`AA 5A` frame (schema 1, 75 bytes). The Pico records the actual duration of
each 1000–1100 ms window and discards partial windows across link or DShot
mode changes. The ESP32 converts counts to rates, drops observations at
1250 ms and clears them on link loss, resync or Pico restart. The ordinary
telemetry and identity checks still apply. Older firmware on either end,
unidirectional DShot and the RMT backend provide no reply rates.

Group readings by their common ESP32 receipt `time_boot_ms`. Only compare
complete groups from the same window. Show missing or stale fields as
`--` and expire a cached group after 2.5 seconds. USB sends at most one
field per MAVLink task pass (32 counters and up to 24 optional readings, at most 1680 bytes per second at
the default rate). Busy TX buffers and parameter downloads can omit fields.
Disabling the named stream suppresses these values. The LoRa link is unchanged.

---

## 7. Payload (torpedo / dropper / lights)

- Servos: `MAV_CMD_DO_SET_SERVO` (183), `param1` = channel, `param2` = PWM µs — driven out the
  PCA9685 servo extender.
- Relays: joystick button functions `JS_RELAY1/2_ON/OFF/TOGGLE` via `MANUAL_CONTROL.buttons`, or map
  as needed. Lights: `JS_LIGHTS1_*`.

---

## 8. Constant-distance moves + movement params

The system is **purely timer-based** — a move is *duration × speed*, no distance sensor or estimate.
Two things make that repeatable:

1. **On-board braking** (always active): reverse thrust scaled by the cruise speed nulls momentum, so
   the vehicle stops where the timer ends instead of coasting.
2. **Thrust normalisation** (opt-in): a slow per-thruster gain learned from measured vs expected RPM,
   plus battery-voltage feedforward. This is what removes the battery-state dependence.

**To get repeatable distance you must enable the trim, in water:**
```
THR_TRIM_EN = 1      # slow RPM-based thrust normalisation (default 0 — keep 0 with props in air)
RPM_MAX     = 3600   # T200 at 16 V; set for your pack (3075 @ 12 V, 3800 @ 20 V)
DSHOT_BIDIR = 1      # required — the trim needs RPM telemetry
```
Optionally also `MOT_BAT_V_MAX` (thruster-pack full-charge volts) once the ESP-NOW voltage link
exists. Full rationale and the physics in `docs/T200_PROFILE.md`.

**Do not** set `THR_RPM_CLOSED_LOOP = 1` or `RPM_LOOP = 1`. That older design put an RPM setpoint
inside the stabilisation loop and oscillated (spin-up → stop → spin-up on a 1° disturbance); it is
off by default for that reason.

### Movement params (`MOVE_*`)

| param            | Default   | Meaning                                            |
|------------------|-----------|----------------------------------------------------|
| `MOVE_CRUISE_MAX`| 0.80      | max normalized cruise speed (clamps p3)            |
| `MOVE_ACCEL`     | 2.5 /s    | translation speed ramp (smooth start)              |
| `MOVE_BRAKE_GAIN`| 0.55      | reverse-thrust fraction during brake               |
| `MOVE_BRAKE_K`   | 0.60      | brake duration = `K · cruise_speed` (s)            |
| `MOVE_DEPTH_RATE`| 0.10 m/s  | dive/ascend target speed (no splash)                |
| `MOVE_DEPTH_ACC` | 0.10 m/s^2 | the target brakes into its goal at this rate (0 = stops dead) |
| `MOVE_HOLD_XY`   | 2         | on fresh camera flow a move that asks for no travel stays over its point: 1 = dives, 2 = dives and turns, 0 = neither. Looking round (72, -124, 121, -69 degrees; 12 simulated waters) ends 0.11 m off in the middle and 0.26 at worst with 2, 0.50 and 1.06 with 1. The companion removes the camera's offset; one it has 32 cm wrong costs 0.19 and 0.62. Without fresh flow the move runs as before |
| `TURN_HOLD_I`    | 1         | a board turn holds the yaw rate integrator until near its heading (0 = integrate through the turn) |
| `DEPTH_VEL_MAX`  | 0.10 m/s  | depth cascade on: the fastest vertical speed depth error may ask. 0 = the single loop on `DEPTH_P/I/D` |
| `DEPTH_POS_P`    | 1.0 /s    | cascade: desired vertical speed per metre of depth error |
| `DEPTH_VEL_P`    | 2.0       | cascade: heave output per m/s of speed error |
| `DEPTH_VEL_I`    | 0.8       | cascade: integral on speed error (holds the trim) |
| `DEPTH_SEAT_M`   | 0.10 m    | cascade: below this the hull is fully under, and a descent reseats the integral at the learned trim (0 = off) |
| `DEPTH_TRIM`     | 0.05      | cascade: hold trim until a still hold teaches it (`DTRIM_LRN`) |
| `MOVE_YAW_RATE`  | 45 °/s    | default turn rate when p3 = 0                       |

---

## 9. Minimal mission loop (companion side)

```python
m.wait_heartbeat()
arm(m); set_auto(m)
srot_move(m, 0, primary=3.0, speed=0.5); wait_done(m)   # forward
srot_move(m, 4, primary=90, speed=45, mode=1); wait_done(m)   # face 90°
srot_move(m, 5, primary=2.0, speed=0.2); wait_done(m)   # dive to 2 m
# ... perception decides the next high-level verb ...
disarm(m)
```

The ESP32 holds heading and depth on straight legs, brakes to a stop with no drift, ramps dives so
the hull doesn't splash, and aborts+disarms on a leak or tumble — so the companion only ever decides
*what* to do next, never *how* to drive each thruster.

---

## 10. Complete accepted-command reference

Everything the firmware dispatches. **Anything not listed returns `MAV_RESULT_UNSUPPORTED`.**

| MAV_CMD | id | Params / notes |
|---|---|---|
| `COMPONENT_ARM_DISARM` | 400 | p1 1=arm / 0=disarm. Rejection → `STATUSTEXT "PreArm: …"` + `MAV_RESULT_FAILED` |
| `DO_SET_MODE` | 176 | **p2** = custom_mode (table §3) |
| **`SROT_MOVE`** | **31000** | the movement verb — §5 |
| `DO_MOTOR_TEST` | 209 | p1 integral motor 1–8, p2 throttle type (0 = percent), p3 throttle, p4 timeout s. **Requires ARMED.** Re-send ≥2 Hz as a keep-alive; window 600–3000 ms |
| `PREFLIGHT_CALIBRATION` | 241 | p1 gyro · p2 mag · p3 baro · p5 1 = accel 6-point, 2/4 = level. **Requires DISARMED** — armed → `TEMPORARILY_REJECTED` + `STATUSTEXT "Calibration refused: disarm first"` |
| `ACCELCAL_VEHICLE_POS` | 42429 | p1 = 1..6 face, during the 6-point accel cal |
| `DO_START_MAG_CAL` | 42424 | compass cal |
| `PREFLIGHT_STORAGE` | 245 | **p1 = 1** save params · **p1 = 2** factory reset (params **and** learned motor directions) — p1 = 2 **requires DISARMED** (armed → `TEMPORARILY_REJECTED` + `STATUSTEXT`) |
| `DO_SET_SERVO` | 183 | p1 integral channel 1–16, p2 µs — PCA9685 |
| `DO_SET_RELAY` | 181 | p1 integral relay instance 0–7, p2 1/0. **Reaches PCA channels 9–16 only** (instance → `PCA_RELAY_BASE_CH + n`). To drive a switch channel in the 1–8 range use `DO_SET_SERVO` — on a `SERVOn_ROLE = 2` channel its pulse width is a level, **≥ 1500 µs = ON**. |
| `USER_1/2/3` | 31010-31012 | yaw / pitch / roll spin (stunt) |
| `USER_4` | 31013 | pattern |

`USER_1` through `USER_4` require a fresh Bar30 sample and at least the
requested clearance below the surface before admission. The stunt clearance
uses `HEADROOM_DEPTH`. The pattern uses p1 when positive and otherwise uses
the same parameter. A denied clearance produces STATUSTEXT.

PATTERN stops on lost sensor data or a timed-out phase and reports the
reason. A turn must accumulate signed yaw in its commanded direction. The
three-second hold phase starts only after the requested depth was reached.
The initial ACK still describes admission. Bottom clearance must be
established for the operating area before using a downward depth offset.
| `USER_5` | 31014 | autotune start |
| `REQUEST_MESSAGE` | 512 | |
| `REQUEST_AUTOPILOT_CAPABILITIES` | 520 | → `AUTOPILOT_VERSION` |
| `PREFLIGHT_REBOOT_SHUTDOWN` | 246 | p1 1 = reboot, 3 = bootloader. **Requires DISARMED** — armed → `TEMPORARILY_REJECTED` + `STATUSTEXT "Reboot refused: disarm first"` |

**Messages handled:** `HEARTBEAT`, `PARAM_REQUEST_LIST`, `PARAM_REQUEST_READ`, `PARAM_SET`,
`COMMAND_LONG`, `COMMAND_INT`, `SET_MODE`, `MANUAL_CONTROL`, and the mission set (`MISSION_COUNT`,
`MISSION_ITEM_INT`, `MISSION_REQUEST_LIST`, `MISSION_REQUEST_INT`, `MISSION_REQUEST`,
`MISSION_CLEAR_ALL`, `MISSION_ACK`).

`COMMAND_INT` maps `x`/`y`/`z` → p5/p6/p7, so an INT-encoded `SROT_MOVE` works (timeout lands in `x`
as an integer).

Revision 15 rejects fractional, non-finite and out-of-range motor/servo/relay
selectors before converting them to integers. It does not round or truncate a
selector to a different actuator.

### Revision 15 result and transport additions

- MOTOR_DETECT reports `MotorDetect start: <run_id>` followed by
  `MotorDetect result: <run_id> <SUCCESS|FAIL|ABORT> valid=<HH>`. A successful run
  requires matching markers, `SUCCESS valid=FF`, and a later confirmed
  MANUAL/DISARMED state. Old firmware's direction lists cannot confirm success.
  See [`docs/MOTOR_DETECT_RESULTS.md`](docs/MOTOR_DETECT_RESULTS.md).
- `KILL_FAULT` is 1 for a fresh second-board encoder-fault reason, 0 for a fresh
  packet without that reason, and NaN when the auxiliary link is invalid. Existing
  `KILL` Boolean meaning is unchanged. See
  [`docs/SECOND_BOARD_FAULTS.md`](docs/SECOND_BOARD_FAULTS.md).
- `KILL_ST` is the kill state the control loop acts on, sent whether or not the power
  board is in reach: 0 clear by the power board, 1 cut, 2 unknown, 3 clear witnessed by
  the ESCs (`KILL_ESC_WIT`, the power board's ESP-NOW silenced underwater). `KILL` goes
  silent with that link; `KILL_ST` does not. Absent before the control loop's first
  tick. `KILL_INH` is 1 while the output inhibit those states latch is set (cleared only
  by disarming).
- Mission upload requests and all mission replies target the actual requester's
  MAVLink system/component. Items from a different upload peer cannot advance
  the active upload. Mission execution remains unimplemented (upstream #38).
- LoRa v2 uses 125 ms half-duplex slots on the existing 433 MHz / 250 kHz / SF7 / 4:5
  profile. The ground bridge and vehicle must run matching v2 firmware. The link
  acknowledges radio admission separately from terminal `COMMAND_ACK`. Slower ESC and
  power data run every fourth slot and bounded LoRa reply fragments share other slots.
  The companion USB MAVLink contract is unchanged. For the paired update and
  rollback procedure, see the [ground-station rollout notes](https://github.com/Compasless/srot-ground-station/blob/main/tests/bridge/README.md#paired-lora-v2-rollout).
- LoRa messages enter a bounded queue and dispatch only on Task_MAVLink. DISARM has a
  reserved entry and cancels earlier pending actuation. Full or
  expired requests are not acknowledged as accepted. Their original receive time
  is retained; waiting in the queue does not refresh pilot/link liveness. See
  [`docs/COMMAND_DISPATCH.md`](docs/COMMAND_DISPATCH.md).

During a failsafe SURFACE the board retains surface authority until disarm.
If a failsafe condition appears during operator-selected SURFACE, the board
starts the same latched failsafe and begins the shallow-water disarm hold.
Direct motor tests are accepted only while armed in MANUAL or STABILIZE.
Ordinary mode changes, MOVE, motor test, stunts and tuning cannot take it over.
Joystick arm and disarm use the same admission path as the MAVLink arm command.
An explicit mode transition or disarm retires pending MOVE intent. Re-entering
AUTO starts idle until a fresh MOVE arrives.

### Flare order receive time and retries

`MAV_CMD_SROT_FLARE_ORDER` (31020) accepts 1 to 4 distinct colour codes in
param1 through param4 (integers 1 through 9, followed only by zero padding),
and an integer nonce from 0 through 65535 in param7. The host defines the
colour table. The command stores the order in RAM and actuates nothing.

An identical order and nonce may be retried after an ACK is lost. It is
acknowledged again but keeps the time of its **first receipt**, including when
the command waited in the LoRa inbox. `FLARE_AGE` therefore cannot become zero
again merely because the same command was retried. A new nonce or changed
order replaces the latch. The host must use a new nonce for a new run, even
when its colour sequence is unchanged.

`FLARE_ORD`, `FLARE_NON` and `FLARE_AGE` are separate named-value messages from
one telemetry snapshot. Consumers must join the common board timestamp before
combining them and must age that observation rather than restarting its age on
each read. An ACK contains no nonce and cannot by itself correlate a particular
order. These checks do not provide authentication or prevent a different old
nonce from replacing a newer latch; a run-scoped protocol would be needed for
that guarantee. The Arati companion's order admission is a separate boundary.

### Things that will bite you
- **A re-sent `SROT_MOVE` re-runs.** Start is edge-triggered on `mv_seq`, which increments per
  accepted command — there is no idempotency key. Send once and track the ACK.
- **A new move preempts the running one.** There is no queue, and there is **no separate brake
  phase between the two** — the hand-over is direct. (An earlier revision of this document
  claimed "a quick brake first". It never did that. What *is* true as of 2026-08-01 is that a
  preempting **`stop`** brakes properly, because `start()` now carries the outgoing leg's travel
  axis and speed forward — see the `stop` row in the p1 table.)
- `MV_STATE` / `mv_active` are published **unconditionally**, not only in AUTO. That is
  deliberate: the transition an ACK most needs to observe is a move ending *because AUTO was
  taken away*, and gating the publish on AUTO made exactly that case invisible.
- On completion `MV_TYPE` is **not** re-sent; you get `MV_STATE = 0` and
  `MV_PROG = 1.0` for success, or 0 for failure/cancellation.
- Autotune and motor-tune now **require ARMED**, and **disarming aborts them** (as does leaving the
  mode). Motor test no longer auto-disarms when you stop sending the keep-alive.
- **Absolute `TURN` (`p4 = 1`) needs `MAG_YAW_REF = 1`.** Without it, yaw has no earth reference,
  so "turn to 90°" means 90° from an arbitrary power-on zero — repeatable within one session,
  meaningless between sessions.
- **`MANUAL` mode has no heading or attitude hold.** If a companion sets `MANUAL` to "get raw
  control", it also gives up stabilization; `STABILIZE` is what you want.
- **Depth is positive-down internally but negated on the wire.** See the sign-conventions table.
- **A parameter download wipes nothing, but a `PARAM_DEFAULTS_VER` bump wipes everything.**
  If the board comes up with `STATUSTEXT "Params reset to build defaults"`, the tuning is gone
  and needs restoring from a Bondor export — the vehicle will fly, but not as tuned.
- **`MANUAL_CONTROL` axes are clamped at entry** to `x/y/r` ±1000 and `z` 0..1000. Out-of-range
  values are no longer scaled through (they used to become a full-authority burst after the expo
  curve cubed them), but they are now silently truncated rather than rejected — send in-range values.
- **A `PARAM_SET` that cannot be persisted still applies.** You get `PARAM_VALUE` echoed back plus a
  `STATUSTEXT "<NAME> set but NOT saved (NVS full?)"`. The value is live for this session and will be
  gone after a reboot. A companion that writes params should watch for that message rather than
  assuming the echo means durable.
- **The depth loop has never been exercised closed** — the Bar30 was not fitted while it was
  developed, which is how the inverted sign survived. Bench-verify depth hold and the SURFACE
  failsafe before relying on `DIVE` or on the depth hold that underlies every other primitive.
- **New disarm paths during AUTO:** the safety monitor now fails closed on a NaN gyro or NaN depth
  (it used to pass them silently, because a comparison against NaN is false). A sensor going
  non-finite mid-move will abort and disarm rather than continue on garbage.

### Correlated sensor calibration reports

Sensor calibration emits sticky STATUSTEXT messages `Cal start: <run> type=<type>`
and `Cal result: <run> <SUCCESS|FAIL|ABORT> <reason>`. Run IDs are nonzero uint32
values, incremented for each started routine and scoped to the board boot. Types
are 1 gyro, 2 six-face accelerometer, 3 magnetometer, 4 pressure zero and 8 level.
Reasons are `none`, `motion`, `imu`, `pressure`, `range`, `timeout`, `cancelled`
and `unsupported`. A changed/cancelled active request reports ABORT. New sensor
requests are temporarily rejected until the prior start and result have been
accepted by the transmitter. Clients must match both reports for the same run
and fail unconfirmed if either is missing. UART acceptance does not prove receipt.
Legacy QGC diagnostics and MAG_CAL reports are still emitted for existing clients.
SUCCESS confirms the in-memory calibration result. Flash persistence has its
separate save/failure reporting and requires disarm. Arati commissioning clients
can consume these messages without changing MAVLink command IDs or parameter units.

### Stunt failure handling

Standalone STUNT and AUTO STYLE share a wall-clock deadline of twice the nominal
rotation time plus 5 seconds, capped at the 600-second movement ceiling. Missing
rotation or oscillation therefore ends TIMED_OUT. Non-finite attitude/rate samples
or an invalid request end FAILED. The spin controller emits zero torque when it
ends, including on success. Standalone failures report `Stunt stopped: rotation
timeout` or `Stunt stopped: invalid sensor input`, zero pilot heave for the terminal
cycle, and hand off to DEPTH_HOLD with healthy pressure or STABILIZE otherwise.
Safety-monitor disarm and failsafe SURFACE retain precedence. AUTO STYLE carries
the outcome into its existing sequence-bound terminal COMMAND_ACK.

During pitch revolutions the passive roll and yaw axes use zero body-rate targets.
Roll/yaw spins retain passive roll/pitch angle stabilization where applicable. This
avoids interpreting the Euler roll representation change at pitch inversion as a
roll error. Physical rate/sign, inversion recovery and wet stopping qualification
remain required before exposing these procedures to a mission.

### USER manoeuvre terminal acknowledgments

Fresh direct-USB `USER_CAP=1` advertises this contract alongside MOVE_CAP.
USER_1/2/3/4 now return IN_PROGRESS when admitted. Progress 0 means admitted;
1–99 confirms control-loop execution and progress, and terminal ACCEPTED with
100 means completed. CANCELLED means disarm or an explicit mode/move change.
FAILED means controller failure, power inhibit, failsafe, sensor loss, safety
interruption or timeout. `COMMAND_ACK.result_param2` gives the reason, 0 none,
1 timeout, 2 disarm, 3 failsafe, 4 propulsion-power inhibit, 5 sensor loss,
6 safety monitor, 7 mode change, 8 controller failure. Replies target the
original source system/component. Initial ACK is distinct from completion.

One USER manoeuvre may be outstanding. Identical active retries from the same
sender return IN_PROGRESS without restarting. A different request is temporarily
rejected until the terminal ACK has entered the reliable transmitter. A repeated
COMMAND_LONG with nonzero confirmation can replay the last completed request's
terminal reply when command, sender and param1 match. A fresh intentional request
uses confirmation 0. A client must serialize these commands because there is no
request token on this legacy interface. Reboot or missing terminal reply leaves
the procedure unconfirmed. Retained UART acceptance does not prove radio receipt.

Admission requires an armed piloting mode (MANUAL, ACRO, STABILIZE or DEPTH_HOLD),
no failsafe or power inhibit, and fresh pressure with the requested surface
clearance. Competing tuning/service modes are refused. Safety/failsafe/disarm
remain above the manoeuvre in output precedence. Completion, cancellation and
failure survive comms lock misses and TX backpressure. A 600-second absolute
outer deadline bounds the command record even if control-loop start is missed.
Existing mode/command IDs and parameter units stay compatible. Arati must gate
operator procedure exposure on the terminal-result contract and output-isolated
qualification. No USER manoeuvre is added to routine mission execution.

### One-shot telemetry and clock synchronization

REQUEST_MESSAGE accepts integer MAVLink 2 message IDs. HEARTBEAT, ATTITUDE,
SCALED_IMU2, SCALED_PRESSURE2, VFR_HUD, SYS_STATUS, POWER_STATUS and
AUTOPILOT_VERSION have one-shot responses using the scheduled stream encoders.
Unsupported IDs return UNSUPPORTED, invalid IDs return DENIED, and unavailable
sensor/snapshot data or TX capacity returns TEMPORARILY_REJECTED. A one-shot
request leaves periodic stream rates unchanged. STATUSTEXT retains the existing
boot-banner replay request. Other messages keep their own services.

TIMESYNC requests (tc1=0) addressed to this system/component or broadcast receive
a TIMESYNC response addressed to the requester's system/component. The response
mirrors ts1 unchanged and reports ESP32 monotonic boot time in nanoseconds in
tc1, using the same esp_timer clock as camera capture admission. Responses are
ignored to prevent reply loops. The companion must estimate round-trip delay,
filter offsets and invalidate its clock mapping on board reboot. This responder
keeps the boot clock and capture freshness rules intact. UTC requires a separate
host reference. Arati may use it for paired log alignment and camera timing after host-side
validation. SD-log download remains a separate unsupported service.

Protocol reference: https://mavlink.io/en/services/timesync.html

### Sensor-health suppression and timestamp provenance

ATTITUDE and SCALED_IMU2 are suppressed by their shared encoders when the IMU
health flag is false or a sensor snapshot is unavailable. VFR_HUD and
SCALED_PRESSURE2 are suppressed when depth is unavailable or stale. This applies
to normal streaming, parameter-download streaming and one-shot requests. A valid
numerical zero is transmitted. Non-finite or unrepresentable inertial fields are
refused before fixed-point conversion. SCALED_IMU2 acceleration remains linear
acceleration plus gravity, in mg, with gyro in mrad/s and magnetometer in mgauss.

Current ATTITUDE/SCALED_IMU2 time_boot_ms is the stream-task encoding time. It
labels a snapshot of the latest received fields. Each field's sensor acquisition
instant remains unspecified on this message. The ordinary build enables attitude, gyro and gravity
reports. Only the fused-distance profile enables the additional linear-acceleration
report and preserves its separate receipt timestamp. Its linear-plus-gravity
telemetry therefore requires that profile for dynamic acceleration. The ongoing
per-family timing contract is tracked in Arati #502. TIMESYNC establishes the
relationship between clocks, while each measurement still needs its own original
receipt/acquisition identity. Host freshness checks should continue using health
and arrival-age evidence while that coordinated contract is completed.

### Independent IMU receipt freshness

All builds retain separate board receipt timestamps for attitude, calibrated gyro,
gravity, linear acceleration and magnetometer reports. Only the matching accepted
SH-2 report advances its timestamp. Driver reset or full reinitialization invalidates
all report timestamps and advances an IMU generation. Publication preserves those
timestamps, including invalidation when no new report was accepted.

The existing 500 ms IMU budget applies independently to attitude and gyro. Arming,
control, USB health/telemetry and LoRa attitude validity require both reports fresh.
The control loop rechecks its copied timestamps when the sensor mutex is unavailable.
Existing IMU-loss output/failsafe policy handles expiry. Invalid vectors and reports
during reset recovery cannot refresh family timestamps. Other family timestamps are
retained for the coordinated provenance contract. SCALED_IMU2 additionally requires
a gravity receipt within 500 ms, and fused-distance builds require a linear-acceleration
receipt within the same budget. A stopped acceleration family suppresses SCALED_IMU2
while fresh attitude and gyro can continue supplying ATTITUDE. Other consumers and
on-wire per-family metadata still require the remaining Arati #502 integration.
Existing ATTITUDE/SCALED_IMU2 stream-time wire fields and parameter tuning survive.

Sensor calibration uses the matching report receipt age as well. Magnetic calibration
requires a magnetic report within 500 ms. Six-face calibration captures a requested
face only with fresh gravity, healthy attitude/gyro, finite values and stationary
gyro. Expiry or invalid samples finish with the existing `FAIL imu` result, and
motion produces `FAIL motion`. Six faces with a span of 0.2 m/s² or less on any
axis finish with `FAIL range`, preserving the previous calibration. These checks
do not establish mounting orientation or physical sensor accuracy.
Motor detection fails and clears its output override if attitude/gyro freshness
is lost or gyro components are non-finite. Output-clear mutex misses are retried.

### Hengla build identity, schema 1

`AUTOPILOT_VERSION.os_sw_version = 1` identifies the build-identity schema.
Concatenate `middleware_custom_version[8]` followed by `os_custom_version[8]`
as raw bytes, then encode lowercase hexadecimal to obtain the 128-bit `build_id`.
This is the first 16 bytes of the ESP application descriptor's ELF SHA-256.
`flight_custom_version` remains the HENGLA product tag and
`middleware_sw_version` remains the compatibility revision. A missing/invalid
descriptor or zero ELF hash yields schema 0 and zero identity bytes. Legacy
schema 0 is identity unknown. Query with REQUEST_MESSAGE AUTOPILOT_VERSION or
REQUEST_AUTOPILOT_CAPABILITIES while disarmed.

Each clean-source ESP32 CI artifact contains `build-manifest.json`, pairing the
ID with the complete ELF SHA-256, source commit/tree, clean/patched status,
profile, target, output backend, resolved build flags/packages, and final ELF,
BIN and MAP hashes. The manifest generator verifies that the binary's embedded
ELF hash matches the retained ELF and that source records remain clean and
unchanged across the build. Manifest publication is restricted to clean CI
builds. Local modified builds can report an identity without a CI manifest.

Hosts must match schema and identity to a trusted manifest and retain its full
source/profile/artifact evidence. An ID alone supplies no attestation. Unknown
or unmatched builds remain unverified. Installed-artifact qualification and
companion verification remain tracked in SROT #112 and Arati #606/#618.

### Pico build identity, schema 1

Pico builds retain a GNU linker SHA-1 build note in flash. The first 16 bytes
form its read-only ID, independently of Hengla's ID. Pico sends the additive
`AA 58` identity frame defined in `shared/thruster_link_proto.h` once per second
when UART TX capacity is available. Its CRC16, schema, protocol revision, target,
backend, ID and Pico uptime are independent of existing command/config/RPM frames.
Identity frames cannot refresh RPM telemetry liveness. Protocol 3 uses the
23-byte masked command layout and retains the config/RPM telemetry layouts.
A legacy or mismatched Pico identity cannot satisfy current pre-arm compatibility checks.

Hengla accepts a supported, nonzero ID only with fresh telemetry and an identity
uptime at least as recent as the latest telemetry uptime. It invalidates identity
on telemetry timeout or a backward Pico uptime, and expires identity after
2500 ms even if telemetry continues. Natural uptime rollover preserves validity.

Direct USB publishes `PIC_SCHEMA`, `PIC_PROTO`, `PIC_TARGET`, `PIC_BACKND` and
`PIC_B0` through `PIC_B7` approximately once per second. A complete valid group
uses the original board receipt time of the identity frame as every message's
`time_boot_ms`. Each B field is an exact unsigned 16-bit integer carried in a
float. Reconstruct bytes `2*i`, `2*i+1` as the low then high byte of `PIC_Bi`,
and encode the resulting 16 bytes as lowercase hexadecimal. Target 2 denotes
RP2350 and backend 1 denotes PIO DShot. `PIC_PROTO=3` names the current command/
telemetry compatibility revision. `PIC_SCHEMA=0` clears identity when unknown,
stale, reset, on the standalone RMT backend or when the snapshot mutex is busy.
Hosts must require all fields from one receipt timestamp, invalidate on schema 0,
expire incomplete/absent groups, and match a trusted Pico manifest before
reporting a verified build. Fragments from separate timestamps cannot be combined.

The Pico CI artifact contains `build-manifest.json` with profile/target/backend,
protocol revision, source/toolchain evidence, full ELF SHA-256 and final BIN/ELF/
UF2 hashes. Its `identity_algorithm` is `gnu-linker-sha1-prefix128`. The generator
extracts the actual linker note and checks that the same note is in the BIN.
Build identity supports artifact matching and supplies no security attestation.

### RPM configuration admission

Hengla parameter writes and Pico configuration frames share the same finite-value
bounds. RPM_KP is 0..5, RPM_KI 0..1 per 500 µs output cycle, RPM_FF_A 0..0.001,
RPM_IDLE 0..1500 rpm, RPM_MAX 1..32000 rpm, RPM_FILT and RPM_SLEW 0..1,
RPM_MIN_TGT 0..1000 rpm, and MOT_SPIN_MIN 0..0.5. RPM_LOOP and DSHOT_BIDIR
accept exactly 0 or 1. Invalid writes leave the existing live/stored value intact.
Non-finite scalar parameter writes are rejected at the shared parameter setter.

On boot, invalid stored values use only that row's compiled default in RAM.
A warning reports the affected row count. Existing NVS values remain available
until an explicit parameter write or save. Valid stored tuning is preserved and
the defaults schema version is unchanged.

Pico rejects the entire CRC-invalid or out-of-range config frame and increments
the `cfg_bad` counter in its USB diagnostic line. Valid frames replace one pending
snapshot under the existing command mutex. The output core applies the complete
snapshot at its next cycle. Runtime DShot driver replacement retains its disarmed
gate.

### Pico PI feedback freshness and anti-windup

RPM_KI retains its integral step per 500 µs output cycle. Integration runs once
per newly accepted eRPM report and uses that report's receipt interval in these
units. Extended telemetry, CRC failures and missing packets cannot refresh eRPM
age or repeat an integral update. Conditional integration accepts only the
increment available through the final saturation, slew and spin-floor limits,
and allows unwinding toward the available output.

An eRPM age of 50 ms clears PI state and leaves shaped feedforward active.
The first recovered sample seeds the RPM filter without integrating the missing
interval. Raw mode, neutral, disarm, beacon and driver replacement clear PI state.
The Pico sets TL_ST_WARNING while armed in closed-loop RPM mode with stale eRPM.
Hengla forwards the live warning bitmask as `ESC_WARN`, with bit i naming channel
i+1. NaN means the current warning status is unavailable. Rising warning bits
also produce `RPM feedback invalid mask=XX feedforward` STATUSTEXT. A snapshot mutex
miss or stale Pico telemetry cannot claim a clear warning mask.

Physical load-step, reversal and telemetry-drop qualification remain open in #62.

### RPM direction validity

Pico status bits now include DIR_TRACKED (0x10), DIR_KNOWN (0x04) and REVERSING
(0x08). Existing command/config/telemetry layouts are preserved. DIR_KNOWN means
direction inferred from a fresh magnitude below 60 mechanical rpm while a
non-neutral command was applied. This is command/low-speed provenance. Independent
rotor direction remains unmeasured.

A command-direction change or 50 ms eRPM gap invalidates the inference immediately.
Reversal remains explicitly unknown until a fresh low-speed receipt under the new
command. No elapsed-time rule assigns the requested sign. Unknown direction can
persist if low-speed packets are absent. Neutral, reset and driver recreation
require new evidence. Reported RPM retains positive magnitude while unknown.
The existing TL_ST_RPM_VALID bit denotes a new magnitude sample.

Pico PI correction requires DIR_KNOWN plus fresh eRPM. Unknown direction clears
the integral and uses the existing shaped-feedforward warning policy. Hengla
clears signed-RPM timestamps when direction is unknown, so MOTOR_TUNE refuses
that input. Thrust-trim learning requires direction-known samples younger than
50 ms. Overspeed monitoring and unsigned ESC_TELEMETRY magnitude remain available.

Direct USB `RPM_DIR` is the fresh direction-known channel bitmask, and `RPM_REV`
is the reversal-pending mask. NaN denotes unavailable or legacy untracked status.
Signed ESC_STATUS banks are emitted only when all four channels have fresh inferred
direction. Unsigned ESC_TELEMETRY banks continue carrying magnitude. Hosts must
preserve the distinction between an inferred direction and independent measurement.
Exact-assembly physical direction validation remains open in #88. Existing firmware without DIR_TRACKED
supplies unknown signed direction to the new learning gates.

### Per-channel RPM receipt evidence, schema 1

Pico sends the additive CRC16-protected `AA 59` frame in
`shared/thruster_link_proto.h` at up to 50 Hz when UART capacity is available.
Each channel carries raw unsigned mechanical RPM, a uint16 sample sequence,
receipt age in microseconds, inferred direction and validity/reversal flags.
Only an accepted eRPM report advances the raw sequence and 64-bit Pico receipt
timestamp. The age is evaluated against the frame's 64-bit Pico boot clock after
the shared-state snapshot. Extended telemetry and retransmission preserve the
sample identity. Sequence wraps modulo 65536. Frame boot time minus sample age
recovers the original Pico receipt time for valid samples. Sensor acquisition
time is unavailable on the ESC protocol.

Here RPM_VALID means the raw receipt is younger than 50 ms at frame construction.
DIR_KNOWN remains command/low-speed inference. Unknown direction is 0, inferred
reverse/forward are -1/+1. Missing or older-than-uint32-range ages saturate to
UINT32_MAX and clear validity. Driver recreation invalidates raw receipt stamps.

Hengla validates schema, CRC, ranges, direction consistency and frame ordering
against the active Pico telemetry clock. Duplicate or reordered frames cannot
refresh the cache receipt. Metadata cannot keep the RPM link alive. Link loss,
detected Pico reset, metadata expiry or unsupported schema invalidate the cache.
A nonzero uint16 relay epoch changes when an established cache is invalidated.
This epoch marks observed transport/reset boundaries. It supplies no boot attestation.

`REQUEST_MESSAGE DEBUG_FLOAT_ARRAY` (350) queries the latest evidence. Missing,
expired or busy snapshots return TEMPORARILY_REJECTED. `RPM_CAP=1` advertises the
encoder once per second. Scheduled message 350 defaults to disabled and uses the
existing SET/GET_MESSAGE_INTERVAL API. A commissioning client can request 5 Hz
with interval 200000 µs, accounting for the roughly 264-byte packet in its link
budget. Existing telemetry defaults are preserved.

The reply has `array_id=1`, name `RPM_EVID`, and 58 float slots containing exact
integers. Header `time_usec` is the original Hengla receipt time of this metadata
frame. Repeated queries preserve that header and all source identities.

| Slots | Meaning |
| --- | --- |
| 0 | Schema 1 |
| 1 | Hengla relay epoch, nonzero uint16 |
| 2..5 | Pico frame boot microseconds, four low-to-high uint16 words |
| 6+6*i | Channel i+1 raw magnitude in mechanical RPM |
| 7+6*i | Channel sample sequence, uint16 |
| 8+6*i, 9+6*i | Raw receipt age, low and high uint16 words |
| 10+6*i | Direction -1, 0 or +1 |
| 11+6*i | Validity/direction/reversal flags |
| 54..57 | Reserved, zero |

Clients must validate schema, finite integral fields and word ranges, group by
epoch/frame time, preserve each raw source receipt identity, and invalidate on
epoch changes or expired relay receipts. Add elapsed relay/host age when deciding
current freshness. Pico and Hengla clocks remain distinct. UART transport latency
and sensor acquisition timing remain unmeasured. This diagnostic transport
provides the original decode receipt evidence needed by Arati #502/#509.
The existing filtered-RPM control interface and installed hardware qualification
remain separate from the raw evidence stream.

### Fused-distance IMU reset boundary

The fused-distance profile carries the driver's IMU generation through the control
snapshot into its pose history. A generation change discards the old heading
history and terminates an active measured leg with VELOCITY_LOST and zero horizontal
demand. This applies even when the control task misses the transient invalid
sensor snapshot and sees fresh post-reset attitude at the same yaw value.
Subsequent measured legs require camera captures covered by post-reset heading
history. Pre-reset camera samples cannot use the new attitude origin. Existing
distance command numbers, terminal-ACK semantics and parameter tuning are preserved.
Fused-leg admission stages its estimator/controller and commits them only after
all start checks pass. Rejected history, covariance, velocity or command inputs
preserve the previously active leg's reference, progress and estimator state.

### Queued fault reporting

Core-1 status notices use sixteen fixed slots, each holding the 50-byte MAVLink
text plus a local terminator. Core 0 selects the highest severity first and FIFO
within a severity. On overflow, a more severe incoming notice replaces the oldest
queued notice at the lowest severity. Otherwise the incoming notice is dropped.
The slot currently being transmitted remains reserved until that attempt finishes.

Failed TX retains the notice for a later update. Each update sends at most four
queued notices, with UART and OLED work outside the queue spinlock. Once the queue
catches up, a WARNING reports `N status messages dropped`. Reporting failure keeps
that count pending, including new losses during the report. The counter saturates
at UINT32_MAX and then reports `>=4294967295 status messages dropped`.
Direct and queued STATUSTEXT packing pads the fixed-length wire text safely.

SET_MODE now returns a requester-addressed COMMAND_ACK with command
MAV_CMD_DO_SET_MODE (176), including denied modes and temporary state/calibration
contention. Queued expiry/cancellation uses the same ACK. Successful changes
request an immediate heartbeat. DO_SET_MODE validates a whole supported custom
mode before narrowing. Surface failsafe retains priority. SET_MODE retains its
existing custom_mode interpretation regardless of base_mode. Host mode clients
must check the ACK and confirm the resulting heartbeat mode.

SYS_STATUS.errors_comm now reports cumulative USB MAVLink parser failures,
saturating at 65535. drop_rate_comm reports parser failures divided by decoded
frames plus parser failures in centi-percent over each elapsed one-second-or-longer
reporting window. An idle window returns zero. These fields cover the direct USB
parser, with CRC/signature failures included. Missing sequence numbers, random
bytes outside a recognized frame and physical LoRa packet loss are unmeasured.

### Manual-control ownership

MANUAL_CONTROL accepts vehicle target 0/1. The first fresh sender admitted under
the control mutex owns both axes and button edges until one second after its
last accepted receive timestamp (MANUAL_FRESH_MS). Other system/component pairs
are ignored while that source is fresh. A control-lock miss, foreign target,
stale/future receipt or reordered owner receipt changes no pilot state or button
history. Explicit command dispatch uses the existing arming and mode admission.
Safety-monitor disarm and failsafe SURFACE retain their in-loop precedence.

On acquisition, reacquisition after expiry or AUTO pilot handoff, current held
buttons seed the edge history. Release and press again to invoke a button action.
Stop the current sender's manual stream and wait one second before transferring
pilot control. A neutral frame still belongs to its sender and renews ownership.
Pilot ownership and conflicting-sender warnings appear in STATUSTEXT, with
conflicting-sender warnings limited to once per second.

PILOT_SRC is a NAMED_VALUE_FLOAT containing system_id * 256 + component_id for
the fresh accepted sender, with the original pilot receive time in time_boot_ms.
Aged/unowned input reports NaN. A missed control snapshot suppresses the report.
It uses the existing named-value stream interval, including parameter downloads,
and the LoRa control-reply relay. At the default 2 Hz it adds about 60 bytes/s to
the direct link before radio framing. Its numeric value is an exact uint16.
The LoRa tap limits unchanged ownership reports to 1 Hz and forwards changes
immediately, including loss of ownership. Bondor permits a two-second age for
the displayed radio identity while independently requiring fresh radio beacons.
ACKs retain highest priority. After three priority frames the relay admits one
queued parameter or active-frame reply, preventing starvation under continuous
capability traffic. This is coordinated with srot-ground-station. Packet layouts
and existing parameter tuning survive.
Compact radio RPM is emitted as signed ESC_STATUS only while the paired Pico
telemetry and every active output's direction-qualified RPM remain fresh.
Inactive outputs encode zero. Unknown or stale active RPM withdraws the whole
compact RPM report. The ground bridge reports unknown KILL when fresh power-board
voltage is absent, matching the direct link's unknown-state semantics.
A consumer must validate integrality/range, original board timestamp and local
receive freshness. Relay arrival supplies no new pilot measurement. An absent
field means ownership reporting is unavailable. The operator display labels it
as the reported pilot. Existing parameter tuning survives.

Rate feedforward in STABILIZE and ACRO now participates in the PID's own
saturation and allocation anti-windup. Existing feedforward parameter units and
stored tuning values apply. Zero-feedforward behavior is preserved. Nonzero
feedforward can reach saturation sooner than its PID term alone, so it now
holds integration that would increase the saturated demand. Hardware retuning
and loaded response qualification remain part of commissioning.

Production builds now include the geometry selector. FRAME_CLASS retains its
stored value and takes effect after reboot. A stored class 3 activates the
Arati-7 CAD allocation after this firmware update, including on a board that
previously used the legacy matrix because the selector was compiled out.
FRAME_ACT reports the active class periodically. DEF_FRAME_CLASS is 4 in
esp32-icm-arati and 0 in every other image, and
NVS defaults are retained. Verify output mapping and each MOT_n_DIRECTION for
the installed hull before powered commissioning. The explicit
SROT_ENABLE_GEOMETRIC_FRAMES=0 build uses the legacy allocation.

Pico stall diagnostics now use magnitude within each DShot direction band.
Full reverse and full forward are both eligible. Only fresh RPM feedback can
advance the existing 1000 ms near-zero stall interval. Feedback expiry clears
the interval. Wire status bits, raw command mapping and tuning units retain
their current definitions. Physical loaded-stall/reversal qualification remains
in the ESC and release hardware issues.

Motor calibration latches the active frame's output count. Arati-7 routines use
seven outputs, with the existing eight-slot direction representation. Inactive
outputs are excluded from success masks and progress. Output-state write failure
ends calibration with an output failure and queued operator feedback. Successful
and failed motor-calibration completion clears its override before reporting the
terminal result. Abort retains the independent output-clear retry. Core-1
calibration lock attempts use a 2 ms budget. Parameter values and tuning units
retain their current meanings.

### Revision 19 companion-optional manual operation

Bondor-only MANUAL, STABILIZE, ACRO, DEPTH_HOLD and motor tests work with the
normal companion identity configured. The named companion-loss failsafe applies
to AUTO and companion-owned pilot control. Arm/disarm transitions clear the old
pilot owner and stick demand. GCS-loss, physical kill and other safety checks
remain active. A latched SURFACE requires disarm before mode changes. See
[JETSON_COMMS.md](JETSON_COMMS.md#companion-optional-control-in-revision-19).

### Per-output RPM validity (arati_ws #720 D)

On direct MAVLink, each unsigned ESC_TELEMETRY_1_TO_4 / ESC_TELEMETRY_5_TO_8
pair is followed by NAMED_VALUE_FLOAT `RPM_VALID` (bit 0 = M1 through bit 7 = M8).
The mask uses board time in milliseconds. Match the same source and the preceding
two MAVLink sequence numbers modulo 256. Discard unmatched slots. A set bit
requires an active, present output and an eRPM receipt younger than 50 ms at
the ESP32 snapshot. Only a set bit qualifies a zero as measured. A missing bit
means unavailable, including during a state lock miss. The bank's count field
still indicates presence, which can come from extended telemetry alone.
Signed ESC_STATUS retains its separate direction requirement. No Pico protocol,
control, parameter, arming or failsafe change is required.

### Bar30 disarmed recovery check

Hengla accepts command 31021 with param1 = 30 and all other parameters zero.
ACCEPTED acknowledges one queued check. SensorRead rechecks disarm within
250 ms and reports cancellation if busy, armed or expired. A pending check
or a repeat within 10 s returns TEMPORARILY_REJECTED. This uses the runtime
bus check, conditional clear, reset and PROM validation path without changing the calibration or
NVS. Wait for the Bar30 ready STATUSTEXT, BARO_HEALT=0, BARO_INIT=0 and
fresh SCALED_PRESSURE2 before treating depth as available. Existing
companions need no change. All pressure units and depth signs are unchanged.
An idle retry logs \`SDA/SCL 11>11 clk0 idle\`. It skips GPIO remapping and
does not increment BAR_CLR. The message describes bus state only. It does
not certify pressure health.

## Opt-in control trace for Bondor PID recordings

ICM control builds advertise `CTRL_CAP=2`. The persistent parameter
`CTRL_TRACE` defaults to 0 (off). Set it to 1 to stream on the direct
link independently of any recorder. Turn it off after capture to resume
the navigation timing, raw ICM detail, stack, heap and ESC reply counter
diagnostics. The ICM health reports remain active. Temperature,
voltage and status reporting continue. The RPM evidence array is independent.

`DEBUG_FLOAT_ARRAY` name `CTRL_TRACE`, array ID 21315, carries one coherent
control snapshot timestamped in ESP32 boot microseconds. Sampling is at
20 Hz, on a 50 ms grid. MAVLink 2 trims the zero tail to at most 144 bytes
per frame unsigned. The nominal budget is 2880 bytes/s. Heartbeat, ACK,
pressure, RPM and fault reports go first. A busy link or parameter list
download can cause gaps. Use board timestamps to measure delivery.
Unavailable controller fields are NaN.

| Float slots | Meaning |
| --- | --- |
| 0-7 | M1-8 post-mixer DShot commands at publication, before downstream inhibition. Inactive slots are zero. |
| 8-10 | Body-rate inputs to each PID before target filtering, rad/s, X/Y/Z |
| 11 | Depth target in m positive down when the depth loop ran |
| 12-13 | Active output bitmask, schema version 2 |
| 14-16 | Controller gyro rates after active filtering, rad/s, X/Y/Z |
| 17-19 | Measured roll, pitch, yaw in radians |
| 20 | Measured depth in m positive down |
| 21-23 | Roll, pitch and yaw attitude targets in radians. Yaw is absent during rate steering, braking or unobservable heading. |
| 24-26 | Normalized roll, pitch and yaw PID return values, including feedforward and limiting, before trim and allocation |
| 27 | Depth PID return value including damping, positive for ascent |

A bypassed PID has no output, including the relay axis during rate tuning.
ESC RPM is an asynchronous measurement with independent validity. Actual
shaft response can differ from commanded output.
