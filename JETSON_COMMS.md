# SROT companion communications reference

See the [companion communications reference](COMPANION_COMMS.md).

For the Mongla ICM propulsion build use 115200 baud on the direct companion
serial port or on the router's SROT UART endpoint. The separate LoRa
bridge and standard ESP32 profile remain at 115200.

Use the active frame mask when evaluating ESC counters. Inactive pins
contribute unavailable slots to `ESC_NONE` and have no valid RPM evidence.
The seven-output Mongla frame uses M1 through M7 on GP6 through GP12.

Optional Pico EDT observations are USB NAMED_VALUE_FLOAT fields `ESC_V1`,
`ESC_TEMP1` and `ESC_STAT1` through output 8. Preserve missing data and
expire by observation window as specified in
[ESC reply diagnostics](COMPANION_COMMS.md#esc-reply-diagnostics).

Hengla reports behaviour revision 20. Signed ARC support begins at revision 16,
which remains the minimum for Mongla PR #619's `move_arc` entry point.
The firmware mirror and source pin advance with this integration.

The optional BME280 hull-pressure frame from `srot_power_subsystem` is
local to SROT's OLED. The Bar30 depth source and the companion's MAVLink
depth and battery fields retain their existing meanings.

## Revision 20 Mongla drive contract

Use `mongla` for class 4 and `esp32-icm-mongla` for its CI profile.
The output-isolated profile is `esp32-icm-mongla-usb-check`. Class 3
retains its distinct `mongla7` name and output order. The name change
preserves frame IDs, calibration keys, output assignments and wire values.

`FRAME_CLASS=4` adds the owner's seven-output stern-pusher layout. Output order
is bow vertical CCW, bow lateral CW, stern lateral CCW, stern vertical CW,
stern axial CCW, starboard vertical CCW, port vertical CW. M8 is disabled.
`FRAME_ACT` identifies the boot-selected frame, independently of a pending
parameter edit. Select `FRAME_REVERSE=0` for the canonical axes.

Control inputs retain forward surge, right sway, up heave, right-side-down roll,
nose-up pitch and right yaw. The geometric coordinates are X right, Y forward,
Z up. Roll is My, pitch is Mx and positive control yaw is negative Mz. Raw CAD
native Z-up positions are translated by `(-19.693,-3.822,21.668)` mm. The datum
is a hull construction reference. Companion IMU, camera/flow extrinsics, plant
geometry and simulation motor indexing must use this bow and output ordering.
MAVLink velocity conventions and movement wire codes retain their definitions.
Fused measured-distance admission accepts frame 3 and frame 4.

The opt-in ICM-control build supplies time-aligned body acceleration and
attitude to measured DIST. Camera admission, units and terminal results use
the same contract. ATTITUDE follows the active control estimate and
SCALED_IMU2 retains its BNO085 source. The disarmed ICM bench profile adds
named raw-axis diagnostics for commissioning.

The paired ESP32/Pico command protocol advances to 3. A CRC-covered `active_mask`
byte follows the eight int16 setpoints, making the command 23 bytes. The Pico
enforces disabled outputs before raw output, RPM idle, startup and beacons.
Identity protocol compatibility continues to gate arming. Update both images.
Config and telemetry layouts retain their existing definitions.
Signed RPM bank admission requires fresh direction evidence for active outputs.
Inactive slots are zeroed and excluded from direction-tracking admission, so
disabled M8 cannot suppress the remaining motors' signed telemetry.

Bondor displays roles from `FRAME_ACT`. The LoRa MAVLink relay forwards active
frame metadata through its bulk queue at most every five seconds, immediately
on a changed value. Bondor expires it after 15 seconds and clears it on a new
session. Pilot/capability reports retain their higher-priority relay service.

The existing parameter defaults version and units survive. Frame 4 separates
learned direction corrections from historical numbering. Stored manual motor
directions and PID gains require physical qualification with the new hull.
Axial thrust polarity, centre of mass and propeller reaction torque coefficients
require hardware measurements. See [the physical map](docs/THRUSTER_MAP.md).

The paired Mongla battery-health consumer receives `BAT_COMP`, the filtered pack
fraction used by allocation. Missing or non-finite voltage retains a valid fraction
while armed and clears it while disarmed. Invalid compensation voltage bounds
disable compensation. Existing tuning units apply.

The paired Hengla and `srot_power_subsystem` ESP-NOW startup sets Arduino's sleep
preference before enabling STA. Receiver startup failures enter the existing retry
path. Companion power admission still requires fresh telemetry. Existing packet
fields, voltage units and receiver tuning apply.

COMMAND_LONG, COMMAND_INT and PARAM_SET accept target system 0/1 and component
0/1. Foreign targets are ignored, including queued command expiry/cancellation
replies. SET_MODE accepts target system 0/1. Every immediate COMMAND_ACK now
names the requester's system/component, including token-less commands and reboot.
Mongla and Bondor consumers must match ACK command and requester identity.
A foreign component's DISARM cannot evict queued pilot intent. Payload constants,
parameter values and tuning units retain their current meanings.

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
Mongla-7 CAD allocation after this firmware update, including on a board that
previously used the legacy matrix because the selector was compiled out.
FRAME_ACT reports the active class periodically. DEF_FRAME_CLASS stays 0 and
NVS defaults are retained. Verify output mapping and each MOT_n_DIRECTION for
the installed hull before powered commissioning. The explicit
SROT_ENABLE_GEOMETRIC_FRAMES=0 build uses the legacy allocation.

Pico stall diagnostics now use magnitude within each DShot direction band.
Full reverse and full forward are both eligible. Only fresh RPM feedback can
advance the existing 1000 ms near-zero stall interval. Feedback expiry clears
the interval. Wire status bits, raw command mapping and tuning units retain
their current definitions. Physical loaded-stall/reversal qualification remains
in the ESC and release hardware issues.

Motor calibration latches the active frame's output count. Mongla-7 routines use
seven outputs, with the existing eight-slot direction representation. Inactive
outputs are excluded from success masks and progress. Output-state write failure
ends calibration with an output failure and queued operator feedback. Successful
and failed motor-calibration completion clears its override before reporting the
terminal result. Abort retains the independent output-clear retry. Core-1
calibration lock attempts use a 2 ms budget. Parameter values and tuning units
retain their current meanings.

## PID integral limit units

Behaviour revision 17 identifies the corrected PID integral units.
Rate `ATC_RAT_*_IMAX` now bounds integral effort in normalized torque units.
Positive Ki updates preserve existing effort, and zero Ki clears it. Zero IMAX
disables integral effort. Depth uses a fixed normalized heave ceiling of 1.0.
Stored parameter values and protocol IDs survive the upgrade. Earlier firmware
limited raw error-time, giving a ceiling of Ki times IMAX, so existing tunes need
wet requalification. Bondor labels the corrected units. Mongla commissioning
must record this firmware change alongside its gain snapshot.

ICM firmware paces bulk named values while preserving snapshot timestamps.
The optional control timing and transmit counters are documented in
`COMPANION_COMMS.md` under navigation timing. No host command changes.

## Pressure scheduling update

Standard and high-resolution firmware advance Bar30 conversions and
startup/recovery PROM reads across sensor ticks. Standard OSR 256 retains 20 Hz sampling.
SCALED_PRESSURE2 defaults to 5 Hz. Scheduled heartbeat, pressure and attitude
messages retry with the next fresh snapshot after an enqueue failure.
Pressure/depth units and stale-data admission are unchanged. The sensor task
reuses the accepted sample when auto-zero commits, avoiding a second conversion.
Use `BARO_HEALT` (0 healthy, 1 jitter, 2 read failures, 3 awaiting
initialization or a valid sample) to
interpret the board's pressure fault state. `BARO_P2P` publishes the raw
peak-to-peak pressure in mbar, including any steady depth change. A healthy
window can exceed `BARO_JIT_MAX` in this raw diagnostic when the bounded
trend correction keeps the residual within the limit. Bondor uses the
reported fault code for its pressure warning.

When `BARO_HEALT=3`, the optional `BARO_INIT` named value gives details over
direct MAVLink. A missing detail still leaves the pressure unavailable.

| `BARO_INIT` | Meaning |
|---|---|
| 0 | Valid pressure received after calibration load |
| 1 | Awaiting pressure |
| 2 | I²C error while sending sensor RESET |
| 3 | I²C error while requesting a calibration PROM word |
| 4 | Incomplete calibration PROM word received |
| 5 | Invalid PROM CRC or blank calibration contents |
| 6 | Pressure conversion failed or yielded an implausible sample |

The original pressure-lockup finding is tracked in control-board issue #60.
Installed shared-bus timing and paired IMU-gap traces remain acceptance work.

## Battery identity in revision 18

`BATTERY_STATUS` id 0 identifies the avionics pack and id 1 the propulsion pack.
Their function fields now carry AVIONICS and PROPULSION respectively.
`SYS_STATUS.voltage_battery` summarizes the fresh propulsion pack, with 65535
for unavailable voltage and unknown current. Bondor consumes explicit pack IDs
and supports the earlier electronics summary for identified legacy firmware.
The LoRa bridge emits explicit pack IDs before its propulsion summary, with
unknown sentinels when a pack is unavailable. LoRa packet fields retain their
existing units and layout. Update the bridge and desktop together.

## Pico recovery in revision 19

Normal arming requires a fresh compatible Pico protocol-2 identity and telemetry.
The active frame's expected ESCs must be present with bidirectional DShot enabled.
Known stall and neutral-startup status refuse arming. ARMING_CHECK=0 permits
missing ESC presence and unknown Hall state for explicit bench work. It retains
the Pico identity/link, startup, known-stall and known-power-cut checks.

The operator selected SURFACE recovery after a Pico loss or reboot. The output
task stops the previous command and publishes a recovery sequence. The control
loop fails active moves, aborts motor routines and selects latched failsafe
SURFACE after the safety-monitor gate. A matching acknowledgement accompanies a
newly computed SURFACE output. Fresh compatible identity/link, valid output
permission and 400 ms of neutral output precede demand resumption. The Pico
independently enforces its continuous neutral qualification at actual outputs,
including disarmed time. A Pico output gap of 50 ms restarts qualification and
requests recovery while armed. Startup status prevents early arming and timed moves.

Kill inhibition and safety disarm retain precedence. Restored Pico communication
can restart SURFACE propulsion under this policy. It cannot resume the displaced
AUTO move. Allocation authority is zero while recovery is pending, preventing
integrator growth against withheld output. SYS_STATUS motor-output health and
critical notices expose the path state. Deploy the paired Hengla/Pico artifacts
and update Mongla's protocol mirror. Installed fault/recovery tests remain pending.

## Companion-optional control

Bondor alone supports MANUAL, STABILIZE, ACRO, DEPTH_HOLD and motor testing.
A companion heartbeat observed earlier in the same boot no longer forces these
modes into SURFACE once that companion disappears. A timed AUTO move from
Bondor can also run without the companion. The separate companion-loss check
applies when the unfinished `SROT_MOVE` or last admitted `MANUAL_CONTROL`
belongs to the configured companion (`FS_GCS_SYSID` / `FS_GCS_COMPID`).
When `FS_GCS_ENABLE` is on, a new companion-owned `SROT_MOVE` requires its own
fresh heartbeat. A request received before that heartbeat gets a terminal
`TEMPORARILY_REJECTED`. An admitted move still gets its terminal result if the
link drops and the board surfaces. Active motor tests and motor calibration
have no dedicated companion-heartbeat requirement. The ordinary five-second GCS-loss check,
physical kill, battery, leak and safety-monitor checks retain their behavior.
An arm/disarm transition clears the prior pilot owner and stick demand. A new
pilot sample establishes ownership. An already latched SURFACE still requires
disarm before changing modes. Normal Bondor-only use retains the default
companion identity and requires no persisted wildcard setting.

The observed Bondor session on December 9 logged repeated companion-lost
SURFACE entries immediately after arming. A separate Thruster 3 stall was also
visible and remains an installed output/RPM qualification item.

Pico identity and RPM-evidence senders use SerialUART's Boolean 0/1 writability
API. Each complete write runs on Pico comms core 1. Each additive frame has
under 1 ms of wire time at 1 Mbaud. The independent output core continues running.
Installed scheduling and interruption bounds remain to be measured. A refused
write retains its timer for retry. Host boundaries
model this Boolean API and refused-write behavior. The initial installed check
exposed the earlier capacity assumption through missing PIC_SCHEMA.

The installed full RPM-evidence stream exposed an unbounded ESP32 UART drain.
The receiver now reads at most 256 bytes per output-task cycle in one nonblocking
batch, preserving partial frames across cycles. Link resynchronization discards
only the queued byte count observed on entry. Continuous incoming traffic cannot
extend either operation indefinitely. Identity publication checks freshness
against a clock sampled with the protected telemetry snapshot, avoiding unsigned
age underflow when the output task publishes after the MAV task's cycle begins.
The original Pico flash restored return telemetry on the same wiring. The bounded
receiver restored bidirectional communication with the updated Pico and its full
evidence stream. Pico command freshness also snapshots the cross-core receive
stamp before reading the clock. A concurrent new command previously produced an
unsigned age underflow, a false link loss and an unnecessary SURFACE recovery.

The output-isolated installed check retained normal arming checks and neutral
pilot commands. MANUAL stayed armed for about 22 seconds after companion
heartbeats stopped, exceeding the five-second companion-loss window. A subsequent
Hall power-cut report inhibited output and triggered recovery. The test then
disarmed immediately. Every identity sample was valid throughout this check.
This check leaves loaded propulsion and physical fault-recovery qualification open.

Hall CUT or stale Hall state latches output inhibition until disarm and re-arm.
That inhibition also cancels Pico recovery qualification and blocks its SURFACE
mode transition. The Pico's neutral-startup status following an intentional
output stop cannot initiate recovery through the kill latch. Genuine Pico loss
or reboot with power permission retains the selected SURFACE recovery policy.
The December 9 direct capture reproduced CUT immediately after a neutral-only
MANUAL run while Pico communication and build identity remained fresh.

### Per-output RPM validity (mongla_ws #720 D)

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

See [opt-in control trace for Bondor recordings](COMPANION_COMMS.md#opt-in-control-trace-for-bondor-pid-recordings) for the CTRL_TRACE parameter and DEBUG_FLOAT_ARRAY schema. The same parameter enables the [local PID log and SD diagnostics](COMPANION_COMMS.md#full-rate-pid-file-on-sd) on supported images.
