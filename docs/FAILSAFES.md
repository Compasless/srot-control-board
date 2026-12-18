# SROT failsafes and mode changes

This inventory covers the installed **ESP32 esp32-icm-mongla** at [c7e4c0d](https://github.com/Compasless/srot-control-board/tree/c7e4c0d) (behaviour 20, build `254c661d1d55b4daf9b6c4f22dc25209`) and **Pico** at [bfe145d](https://github.com/Compasless/srot-control-board/tree/bfe145d) (protocol 3, build `38cb45fdf0a13250406cad9fa9cab093`). Source paths are relative to `src/` at those revisions. Use the Pico revision for `pico/main.cpp`.

**Board** records configuration from Kutum on 2026-12-14 at 11:22:40 UTC+06 (251/251 parameters). On means the rule applies when its trigger and mode conditions hold. It does not mean a fault was active. Fixed timers are compiled into the images. Values are rounded for display. Defaults come from `comms/params.cpp:147-276` and `../include/config.h:482-760`.

**Bench finding.** Active frame 4 requires M1 through M7 (mask 0x7f). An earlier disarmed capture showed presence and valid RPM masks of 0x7e. M1 had no valid reply, M2 through M7 reported zero RPM, and M8 was inactive. With ARMING_CHECK and DSHOT_BIDIR both 1, that mask predicts `expected ESC absent` if earlier checks pass. A later disarmed sample on the same Pico reported 0x7f for both masks. These are time-dependent observations. Check both masks live before interpreting a zero RPM.

### Changes since the recorded firmware

The board inventory below describes the original image. Builds exposing
`ATUNE_AXES` retain successful phases after a rejected measurement and
skip a failed rate's angle. Excessive amplitude ends the run. Loss of
depth that was available at entry rolls back gains and disarms, as do
safety aborts. See [current results](../COMPANION_COMMS.md#autotune-results)
and `control/autotune.cpp:343-431`. No live value for this new parameter
was measured on the recorded image.

## Arm requests

The first failed check wins. Correct the cause while disarmed, then make a new request. A healthy Bar30 is required for depth-dependent operations. It is not a global arm condition.

### Mandatory checks on this profile

Trigger | Threshold or parameter | Action | How to clear | Default | Board | Source
---|---|---|---|---|---|---
Isolated controller build | SROT_ICM_OUTPUT_ISOLATED | Refuse all arms | Use the qualified flight profile | Off | Off | `control/arming.cpp:36`
Logging-only build | SROT_ICM42605 without SROT_ICM_CONTROL | Refuse all arms | Use the qualified flight profile | Off here | Off | `control/arming.cpp:39`
Control state busy | Lock unavailable for 5 ms | Refuse | Wait for control state | On | On | `control/arming.cpp:46`
Surface latch | failsafe_surface set | Refuse | Disarm and wait for latch release | On | On | `control/arming.cpp:48`
STUNT queued | Mode STUNT | Refuse | Select MANUAL or STABILIZE | On | On | `control/arming.cpp:24`
PATTERN queued | Mode PATTERN | Refuse | Select a pilot mode | On | On | `control/arming.cpp:25`
AUTOTUNE selected | Mode AUTOTUNE | Refuse | Select a pilot mode | On | On | `control/arming.cpp:26`
MOTOR_TUNE selected | Mode MOTOR_TUNE | Refuse | Select a pilot mode | On | On | `control/arming.cpp:27`
MOTOR_DETECT selected | Mode MOTOR_DETECT | Refuse | Select a pilot mode | On | On | `control/arming.cpp:28`
Pending autotune | Autotune latch active | Refuse | Clear ATUNE and confirm idle | On, ATUNE 0 | On, 0 | `control/arming.cpp:31`
Wrong active frame | Mongla mount requires FRAME_ACT 4 | Refuse | Verify FRAME_CLASS 4 and reboot to apply | On, class 0 | On, class 4 | `control/arming.cpp:57`
Thruster state busy | Lock unavailable for 5 ms | Refuse | Wait for thruster state | On | On | `control/arming.cpp:66`
Pico link down | No valid telemetry or age >=500 ms | Refuse | Restore fresh link | On | On | `control/arming.cpp:69`
Pico identity missing or stale | No ID or age >=2500 ms | Refuse | Wait for fresh identity | On | On | `control/arming.cpp:74`
Pico incompatible | Schema other than 1 or protocol other than 3 | Refuse | Restore a compatible pair | On | On | `control/arming.cpp:76`
ESC starting | Any expected channel STARTING, 400 ms neutral interval | Refuse | Wait for neutral startup to finish | On | On, M1-M7 | `control/arming.cpp:92`, `pico/main.cpp:499`
ESC stall fault | Any expected fault bit | Refuse | Resolve stall and confirm flag clears | On | On, M1-M7 | `control/arming.cpp:93`
Sensor state busy | Lock unavailable for 5 ms | Refuse | Wait for sensor state | On | On | `control/arming.cpp:99`
ICM attitude unavailable | Invalid IMU, missing stamps, attitude or gyro age >=500 ms, or control gyro age >=20 ms | Refuse | Restore fresh observer and gyro | On | On | `control/arming.cpp:108`, `../include/state_types.h:173`
BNO tilt stale | Observer in holdover at 500 ms (the STATUSTEXT waits until 1.5 s, so a normal turn stays quiet) | Refuse | Restore a fresh tilt reference | On | On | `control/arming.cpp:111`, `control/inertial_attitude.h:166`
Thruster power cut | Fresh PM2 reports CUT or switch fault | Refuse | Resolve fault, verify fresh CLEAR | On | On | `control/arming.cpp:116-122`, `drivers/espnow_link.cpp:81`
Control lock lost at commit | Failed final state acquisition | Temporarily reject | Wait for state and retry | On | On | `comms/mav_commands.cpp:431-460`
Surface latch raced arm | Latch set at final commit | Reject | Disarm and confirm latch released | On | On | `comms/mav_commands.cpp:431-460`

### Additional pre-arm checks

ARMING_CHECK >=0.5 enables this group (default 1, board 1). Runtime checks below are independent of that parameter.

Trigger | Threshold or parameter | Action | How to clear | Default | Board | Source
---|---|---|---|---|---|---
Power unknown | PM2 invalid, no stamp or age >=2000 ms | Refuse | Restore fresh ESP-NOW power state | On, ESPNOW_EN 0 | On, 1 | `control/arming.cpp:116-127`
Power board silent while armed | ESP-NOW age >=2000 ms after a fresh CLEAR, Pico telemetry fresh, every output in use PRESENT, KILL_ESC_WIT 1, DSHOT_BIDIR 1 | Continue: the ESCs witness thruster power; any ESC silent -> UNKNOWN, latched inhibit | Disarm and re-arm on a fresh link | On, 1 | On, 1 | `control/power_witness.h`
Expected ESC absent | DSHOT_BIDIR >=0.5 and any expected presence bit missing | Refuse | Verify all fitted channels reply | On, 1 | On, 1 | `control/arming.cpp:129`
IMU unhealthy | imuFresh false | Refuse (ICM check already runs above) | Restore valid fresh IMU | On | On | `control/arming.cpp:134`
Leak | LEAK_EN >0.5 and PIN_LEAK HIGH | Refuse | Inspect for ingress, dry and verify inactive | Off, 0 GPIO35 | On, 1 GPIO35 | `control/arming.cpp:141`, `drivers/analog_mon.cpp:64`
Low thruster pack | FS_BAT_ENABLE >0.5 and fresh 1 V < voltage < FS_BAT_VOLTAGE, no dwell | Refuse | Restore pack above threshold | On, 1 / 13.2 V | On, 1 / 13.2 V | `control/arming.cpp:151`
Calibration state busy | Lock unavailable for 5 ms | Refuse | Wait for state | On | On | `control/arming.cpp:159`
Calibration running | Routine other than NONE | Refuse | Finish or cancel calibration | On | On | `control/arming.cpp:163`

## Armed operation

**Surface latch** cancels the move, forces SURFACE and rejects competing mode requests. The controller commands zero lateral motion and yaw, targets 0 m and uses fixed upward heave if depth is unavailable. A restored heartbeat alone cannot release the latch. Disarm and verify the triggering condition is clear. **Output inhibit** can leave the reported arm flag set. It takes priority over a SURFACE demand.

Trigger | Threshold or parameter | Action | How to clear | Default | Board | Source
---|---|---|---|---|---|---
Hall CUT or fault | Fresh non-clear switch state | Inhibit output, cancel work, select STABILIZE on entry | Resolve fault, verify CLEAR and explicitly disarm | On | On | `drivers/espnow_link.cpp:81`, `tasks/task_control_loop.cpp:574-611`
Power state lost | Missing, invalid or >=2000 ms old | Same latched output inhibit | Restore fresh CLEAR and disarm | On | On | `tasks/task_control_loop.cpp:234`, `tasks/task_control_loop.cpp:574-611`
Leak | LEAK_EN >0 and leak active | Surface latch | Disarm, inspect and dry | Off, 0 | On, 1 | `tasks/task_control_loop.cpp:1168`, `tasks/task_control_loop.cpp:1230`
Thruster undervoltage | FS_BAT_ENABLE >0 and 1 V < pack < FS_BAT_VOLTAGE continuously for 3000 ms armed | Surface latch | Disarm and restore voltage | On, 1 / 13.2 V | On, 1 / 13.2 V | `tasks/task_control_loop.cpp:1191-1200`
General link lost | FS_GCS_ENABLE >0, no accepted heartbeat or age >=5000 ms | Surface latch | Restore heartbeat and disarm | On, 1 | On, 1 | `tasks/task_control_loop.cpp:1202`, `comms/mav_commands.cpp:115`, `comms/mav_commands.cpp:1215-1221`
Companion AUTO owner lost | FS_GCS_ENABLE >0, previously seen companion heartbeat missing >=5000 ms during its move | Surface latch | Restore owner link and disarm | On, 1 | On, 1 | `tasks/task_control_loop.cpp:1209-1239`, `comms/mav_commands.cpp:122`
Companion pilot lost | Same timeout in companion-owned MANUAL, STABILIZE, ACRO or DEPTH_HOLD outside test override | Surface latch | Restore owner link and disarm | On, 1 | On, 1 | `tasks/task_control_loop.cpp:1206-1239`
Stale companion move request | FS_GCS_ENABLE >0 and owner matches FS_GCS_SYSID / FS_GCS_COMPID without fresh heartbeat | Deny move | Restore matching heartbeat | On, 255 / 191 | On, 255 / 191 | `comms/mav_commands.cpp:647`
Competing mode during recovery | Surface latch still set | Retain SURFACE | Disarm and confirm release | On | On | `tasks/task_control_loop.cpp:640-653`
Depth lost during SURFACE | No usable depth | Fixed upward heave +0.35, no depth-based auto-disarm | Restore depth or disarm | On | On | `tasks/task_control_loop.cpp:336-363`, `tasks/task_control_loop.cpp:1277`
Failsafe reaches surface | Valid depth <0.25 m for 5000 ms continuously with latch set | Auto-disarm | Confirm disarm and resolve initial fault | On | On | `tasks/task_control_loop.cpp:1277-1294`
Pilot input lost | Missing stamp or age >1000 ms | Zero immediately without a stamp, otherwise fade to zero by 1500 ms | Send fresh pilot input | On | On | `tasks/task_control_loop.cpp:173-181`
Stale stick after arm transition | Arm or disarm edge | Clear stored input | Send new command | On | On | `comms/mav_commands.cpp:435`
Invalid depth in AUTO, PATTERN or DEPTH_HOLD | Invalid, nonfinite, jittery or age >=1500 ms | STABILIZE, cancel displaced move | Restore depth and explicitly reselect | On | On | `tasks/task_control_loop.cpp:211`, `tasks/task_control_loop.cpp:766-794`, `tasks/task_control_loop.cpp:918`
Bar30 sample loss | 3 read failures or stale >=1500 ms | Mark unhealthy, request recovery at 10 failures or stale sample pair | Restore valid conversion pairs | On | On | `drivers/bar30.cpp:39-45`, `drivers/bar30.cpp:250`, `drivers/bar30.cpp:319`, `drivers/bar30.cpp:373`
Bar30 init or PROM failure | Reset, bus or CRC failure | Retry reset and PROM, clock only for SDA held low with SCL high, 20 ms boot retry then 2 s backoff | Restore sensor and wait for healthy samples | On | On | `drivers/bar30.cpp:254-309`
Bar30 jitter | 8 samples, peak-to-peak > BARO_JIT_MAX and trend test fails (0.25 m/s cap) | Invalidate depth while noisy | Wait for clean window | On, 15 mbar | On, 25 mbar | `drivers/bar30.cpp:89-135`
Depth sample discontinuity | Derivative sample gap >=150 ms | Reset derivative history | Restore regular samples | On | On | `control/depth_control.cpp:84`
BNO reference unavailable | 500 ms stale | ICM holdover up to 3 s or 8 s gravity-aided, then lose attitude validity | Restore tilt reference | On | On | `control/inertial_attitude.h:166-170`, `control/inertial_attitude.h:197-211`
ICM unavailable outside monitored modes | Invalid observer or stale gyro | Suppress stabilized rotation immediately, warn after >300 ms if previously valid. MANUAL remains direct, translation and heave may persist | Restore valid IMU | On | On | `tasks/task_control_loop.cpp:489`, `tasks/task_control_loop.cpp:1330-1355`, `tasks/task_control_loop.cpp:1535`

General heartbeat and companion ownership are separate. The companion match uses FS_GCS_SYSID and FS_GCS_COMPID (zero fields are wildcards, both zero disable scoping). A Bondor-owned move does not require a Pi heartbeat. Operator-selected SURFACE alone does not start the failsafe auto-disarm timer.

## Safety monitor disarms

These limits run **only while armed** in AUTO, STUNT, PATTERN, active AUTOTUNE or active MOTOR_TUNE. A trip aborts tuning and disarms. Clear the cause and select a safe pilot mode before a new arm request. For depth, the reference is the tune entry depth or the commanded depth in AUTO and PATTERN. ST_DEPTH_DELTA is a deviation limit, not an absolute pool-depth limit. See `tasks/task_control_loop.cpp:1045-1096` for scope and action.

Trigger | Threshold or parameter | Action | How to clear | Default | Board | Source
---|---|---|---|---|---|---
Attitude unavailable | imuFresh false | Disarm, fail move | Restore ICM observer | On | On | `tasks/task_control_loop.cpp:1071-1076`
Invalid attitude | Nonfinite roll or pitch | Disarm | Restore finite angles | On | On | `control/safety_monitor.cpp:23`
Invalid angular rate | Any nonfinite gyro axis | Disarm | Restore valid gyro data | On | On | `control/safety_monitor.cpp:24`
Excess tilt | Absolute roll or pitch > ST_ANGLE_MAX except STUNT and AUTO STYLE | Disarm | Recover stable attitude | On, 70 deg | On, 70 deg | `control/safety_monitor.cpp:28-31`, `tasks/task_control_loop.cpp:1060`
Excess rotation | Any absolute gyro rate > ST_RATE_MAX, including spins | Disarm | Stop rotation | On, 360 deg/s | On, 360 deg/s | `control/safety_monitor.cpp:33-35`
Invalid depth or reference | Either nonfinite where reference applies | Disarm | Restore depth and valid target | On | On | `control/safety_monitor.cpp:45-46`
Depth runaway | Absolute deviation > ST_DEPTH_DELTA | Disarm | Recover depth and check target | On, 2 m | On, 2 m | `control/safety_monitor.cpp:47`
Motor tune overspeed | Absolute RPM > ST_RPM_MAX in MOTOR_TUNE only | Disarm | Stop and inspect tune data | On, 4500 | On, 4500 | `control/safety_monitor.cpp:51-54`, `tasks/task_control_loop.cpp:1068`

## Output and Pico protection

**Output stop** latches for armed or previously permitted output. To reset it, disarm and wait for fresh disarmed demand plus a new disarmed authority observation. Confirm recovery before any later arm. **Pico recovery** is different. Output stops, the ESP32 cancels the move and latches SURFACE. When permission, link qualification, a matching control acknowledgement, 400 ms neutral and Pico readiness all return, SURFACE can restart propulsion automatically. Disarm to end recovery. See `control/output_permission.h:18-53`, `control/thruster_recovery.h:10-32` and `tasks/task_control_loop.cpp:1108-1134`.

Trigger | Threshold or parameter | Action | How to clear | Default | Board | Source
---|---|---|---|---|---|---
Missing demand | No publication, including invalid direction snapshot | Output stop | Restore publication and reset stop | On | On | `tasks/task_control_loop.cpp:273-289`, `tasks/task_control_loop.cpp:1627`, `control/output_permission.h:35`
Stale demand | Age >20 ms | Output stop | Restore control timing and reset stop | On | On | `control/output_permission.h:22`, `tasks/task_dshot_rmt.cpp:97-124`
Stale arm authority | Missing or age >20 ms | Output stop | Restore fresh control state and reset stop | On | On | `control/output_permission.h:23`, `tasks/task_dshot_rmt.cpp:97-124`
Arm mismatch | Armed demand under disarmed authority | Output stop | Wait for disarmed publication | On | On | `control/output_permission.h:35`, `tasks/task_dshot_rmt.cpp:369`
Kill inhibit | Control inhibit set | Latch output fault 32 | Verify CLEAR and reset stop | On | On | `tasks/task_dshot_rmt.cpp:122`
Pico telemetry lost | No qualified link, telemetry age >=500 ms | Pico recovery | Restore telemetry and disarm | On | On | `tasks/task_dshot_rmt.cpp:158-188`, `control/thruster_recovery.h:17`
Pico reboot | Reboot detected even during short dropout | Pico recovery | Wait for ready and disarm | On | On | `tasks/task_dshot_rmt.cpp:157-179`
Pico identity unqualified | Missing or incompatible ID, previously qualified continuous link can tolerate ID expiry | Pico recovery | Restore matching identity and disarm | On | On | `drivers/thruster_link.cpp:287-295`, `tasks/task_dshot_rmt.cpp:184-188`
Unexpected Pico startup | STARTING during armed demand | Pico recovery | Complete neutral interval and disarm | On | On | `control/thruster_recovery.h:17`, `tasks/task_dshot_rmt.cpp:177`
Pico command loss | No valid UART command or age >=150 ms | Stop active motors | Restore valid commands while disarmed | On | On | `pico/main.cpp:45`, `pico/main.cpp:465-467`, `pico/main.cpp:528`
Pico disarmed | Armed flag clear | Stop motor drive | Verify disarmed state before later use | On | On | `pico/main.cpp:467`, `pico/main.cpp:528`
Physical E-stop input | GP15 HIGH, internal pull-down does not detect an open lead | Stop motor drive | Disarm and resolve asserted input | On | On | `pico/main.cpp:423`, `pico/main.cpp:466`
UART E-stop | TL_FLAG_ESTOP set | Stop motor drive | Disarm and resolve ESP32 output fault | On | On | `pico/main.cpp:466-467`
Pico watchdog | 250 ms without feed | Restart Pico | Resolve stalled task, confirm recovery disarmed | On | On | `pico/main.cpp:428`
Startup neutral | Startup, >=50 ms output gap or disarm edge, beacon interrupts readiness | Hold neutral until 400 ms qualified | Wait for ready | On | On | `pico/main.cpp:499-503`
Passthrough | Disarmed service session entered | DShot unavailable, identity not ready | Exit service and confirm normal link | On | On | `pico/main.cpp:375-404`
ESC reply absent | No reply or age >=500 ms | Clear presence, affects next arm | [Reset each ESC and check fresh telemetry](#silent-esc-after-power-on) | On | On | `pico/main.cpp:647`
RPM feedback stale | No valid eRPM or age >=50 ms | Mark invalid, never infer a stopped shaft | Restore fresh eRPM | On | On | `pico/main.cpp:100`, `pico/main.cpp:266`
ESC stall | Armed and present, command margin >=60, fresh filtered speed <100 RPM for >1 s | Fault and warning, blocks subsequent arm | Disarm and resolve stall | On | On | `pico/main.cpp:684-692`, `tasks/task_dshot_rmt.cpp:276`

### Silent ESC after power-on

An ESC silent after passthrough is in its bootloader. A session that connects to an ESC and ends without restarting it leaves the bootloader in its command loop, which has no timeout and which DShot cannot end (Bluejay 0.21.0 `BLHeliBootLoad.inc`). The ESC stays silent until it is restarted or its power is cycled. Measured on 2026-12-14: M7 stayed silent for over two minutes after one such session, and revived when the Pico booted firmware that restarts every ESC.

The Pico now sends every ESC a restart at boot, before its first DShot frame, and the flasher sends one to each on a valid `InterfaceExit`. So rebooting the Pico recovers a stranded ESC, and no passthrough session needs to remember to.

If a channel still has no telemetry:

1. Keep the board disarmed with propellers removed and the kill switch attended. Power-cycle or reset the Pico. Wait for the link to return.
2. Read **new** telemetry and check both `ESC_PRES` and `RPM_VALID` against the active mask. For frame 4, expect both masks to be `0x7f` (M1 through M7, M8 absent). A valid zero RPM is normal at rest.
3. If the channel is still silent, the cause is not a stranded bootloader that the Pico can reach. Power-cycle the thruster supply, then check that channel's signal wire, ESC and motor.

One earlier dropout of M1 is not explained by this: it was still silent in a reading taken after a reported supply power cycle, and recovered after a passthrough session that reset every ESC.

## Automatic mode entries, exits and overrides

**Handoff** means DEPTH_HOLD when depth is usable and STABILIZE otherwise. Existing disarm, cancellation, newer commands and safety overrides take precedence. A completed AUTO handoff clears pilot input and requires a new stick sample. Rows for requested manoeuvres describe what the controller does after admission. They do not authorize a bench manoeuvre.

Trigger | Threshold or parameter | Action | How to clear or resume | Default | Board | Source
---|---|---|---|---|---|---
Move accepted | Admitted SROT_MOVE | Enter AUTO, retire displaced move | Complete or cancel | On | On | `comms/mav_commands.cpp:644-680`
AUTO interrupted | Mode leaves AUTO or disarm | Cancel move, preserve terminal outcome | New request required | On | On | `tasks/task_control_loop.cpp:918-921`, `comms/mav_commands.cpp:440`
AUTO deadline | Move timeout p5, default 60 s, cap 600 s | End via braking and terminal outcome | Check cause and issue new request | On | On | `control/movement.cpp:135`, `control/movement.cpp:288-298`
AUTO ends | Current move completes, fails or times out while still armed in AUTO | Handoff | Fresh pilot input | On | On | `tasks/task_control_loop.cpp:1692-1712`
Manoeuvre depth gate | Invalid depth, age >=1500 ms or depth below positive clearance | Deny STUNT or PATTERN | Restore fresh depth and safe clearance | On | On | `comms/mav_commands.cpp:293-305`, `comms/mav_commands.cpp:488`
STUNT accepted | Armed ticket with HEADROOM_DEPTH clearance | Enter STUNT | Complete or cancel | On | On | `comms/mav_commands.cpp:467-518`
PATTERN accepted | Armed ticket with requested clearance | Enter PATTERN | Complete or cancel | On | On | `comms/mav_commands.cpp:467-518`
STUNT completes | Requested rotation reached | STABILIZE | Resume pilot control | On, STUNT_SPIN_CNT 1 | On, 1 | `control/stunt.cpp:67-91`, `tasks/task_control_loop.cpp:1463-1466`
STUNT invalid | Invalid turn request or sensor input, including gyro gap >20 ms | Fail and handoff | Restore valid turn data | On | On | `control/stunt.cpp:33-49`, `control/stunt.cpp:67-91`, `control/attitude_control.cpp:233`, `tasks/task_control_loop.cpp:1460`
STUNT timeout | 5 s plus twice nominal turn duration, capped at 600 s | Fail and handoff | Check rotation and timing | On, STUNT_RATE 90 deg/s | On, 90 deg/s | `control/stunt.cpp:48`, `tasks/task_control_loop.cpp:1460-1466`
PATTERN completes | Return phase complete | STABILIZE | Resume pilot control | On | On | `tasks/task_control_loop.cpp:1486-1492`
PATTERN bad inputs | Stale sensors, invalid yaw or invalid turn input | Fail and handoff | Restore fresh inputs | On | On | `control/pattern.cpp:98-114`, `tasks/task_control_loop.cpp:1486`
PATTERN turn timeout | TURN_360 >=30 s | Fail and handoff | Check yaw tracking | On | On | `control/pattern.cpp:101-102`, `tasks/task_control_loop.cpp:1486`
PATTERN depth timeout | HEADROOM >=30 s | Fail and handoff | Check depth tracking | On, HEADROOM_DEPTH 0.5 m | On, 0.5 m | `control/pattern.cpp:103`, `tasks/task_control_loop.cpp:1486`
PATTERN return timeout | RETURN >=30 s | Fail and handoff | Check return depth | On | On | `control/pattern.cpp:104`, `tasks/task_control_loop.cpp:1486`
Manoeuvre ticket expires | 600 s outer timeout | Fail ticket, STABILIZE | Check terminal result | On | On | `comms/mav_stream.cpp:1172-1178`
Autotune pending while armed | ATUNE request outside surface recovery or kill inhibit | Enter AUTOTUNE | End tune and clear ATUNE | Off, 0 | Off, 0 | `tasks/task_control_loop.cpp:989-1018`
Autotune oscillation timeout | Fewer than 8 periods in 20 s, discard halves <120 ms | Abort, restore gains and disarm | Review oscillation | On during tune | On during tune | `control/autotune.cpp:58-65`, `control/autotune.cpp:301`, `control/autotune.cpp:357`, `tasks/task_control_loop.cpp:1431`
Autotune amplitude too small | Below twice phase hysteresis | Abort tune and disarm | Review phase amplitude | On during tune | On during tune | `control/autotune.cpp:302`, `control/autotune.cpp:357`
Autotune amplitude too large | Above 0.6 rad/s, 0.5 rad or 0.5 m by phase | Abort tune and disarm | Review measured excursion | On during tune | On during tune | `control/autotune.cpp:97-99`, `control/autotune.cpp:303-305`
Autotune period unusable | Median half-period <=0 | Abort tune and disarm | Inspect timing | On during tune | On during tune | `control/autotune.cpp:307-308`
Autotune period unstable | Fewer than 60% of halves within 40% of median | Abort tune and disarm | Review stability | On during tune | On during tune | `control/autotune.cpp:84-85`, `control/autotune.cpp:310-317`
Autotune ends | Update returns inactive | Clear ATUNE, disarm, AUTOTUNE to STABILIZE | Review tune result | On during tune | On during tune | `tasks/task_control_loop.cpp:1431-1439`
Motor tune feedback lost | Missing RPM or age >50 ms | Fail tune and disarm | Restore valid RPM | On during tune | On during tune | `control/motor_tune.cpp:91-122`, `tasks/task_control_loop.cpp:1412`
Motor tune ends | Completed or failed, including incomplete results | Disarm and select STABILIZE | Inspect reported result | MTUNE_EN 0 | MTUNE_EN 0 | `control/motor_tune.cpp:141`, `control/motor_tune.cpp:180`, `tasks/task_control_loop.cpp:1412-1416`
Motor detect selected disarmed | MOTOR_DETECT while disarmed | STABILIZE | Remain in pilot mode | On | On | `tasks/task_control_loop.cpp:828-839`
Motor detect ends | Routine stops, including invalid IMU or inconclusive result | Disarm and select MANUAL | Inspect outcome and direction signs | On | On | `control/calibration.cpp:471-494`, `tasks/task_control_loop.cpp:801-824`
Motor test expires | p4 duration limited to 0.6-3 s | Clear override, may remain armed | Confirm stop and disarm | On | On | `comms/mav_commands.cpp:709-754`, `tasks/task_control_loop.cpp:1360-1375`
Motor test displaced | Disarmed or outside MANUAL, STABILIZE and MOTOR_DETECT | Clear override | Confirm mode and disarm | On | On | `tasks/task_control_loop.cpp:1360-1375`
