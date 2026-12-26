# The control loop

![One control tick, in code order](media/tick.svg)

The board runs its control loop 500 times a second, on the core nothing else may interrupt. Each run does the same
stages in the same order, and that order is what keeps a safety decision ahead of the motors.

| stage | what it does | where |
|---|---|---|
| `readInputs()` | copies the sticks, attitude, rates, depth and mode, under short locks. A stale stick ramps to zero | `task_control_loop.cpp` |
| gates | kill state, then arming, then the failsafe. A failsafe can take the mode to SURFACE in the same run | `task_control_loop.cpp`, `control/arming.cpp` |
| demands | the mode becomes six demands: roll, pitch, yaw, heave, surge, sway | `computeDemands()` |
| feedforward | the learnt trim is applied to the demands | `feedforward::applyTrim()` |
| `mixer::mix()` | six demands become one output per thruster | `control/mixer.cpp` |
| `toDshot()` | shapes each output and applies the motor's direction | `control/mixer.cpp` |

The outputs go to a separate DShot task, which sends them on its own clock at `TASK_DSHOT_HZ` (500 Hz). The
delivered thrust is fed back to the attitude and depth loops, so the next run sees what was actually applied.

**Key point:** the stages are drawn in order, not to scale. The repository has no measured width for each stage, and
a width invented for a picture would be a claim the code does not make.

## The numbers in the loop

| name | value | what it is |
|---|---|---|
| `CONTROL_LOOP_HZ` | 500 | the loop rate; a period of 2 ms |
| `TASK_DSHOT_HZ` | 500 | the thruster output rate |
| `IMU_STALE_MS` | 500 | an attitude older than this is not used |
| `DEPTH_STALE_MS` | 1500 | a depth older than this is not used |
| `MANUAL_FRESH_MS` | 1000 | sticks older than this ramp to zero |
| `PICO_LINK_TIMEOUT_MS` | 500 | no telemetry from the Pico this long: the link is flagged down |

Source: `include/config.h`. The full ladder of what happens when each one goes stale is in [the failsafe inventory](FAILSAFES.md).
