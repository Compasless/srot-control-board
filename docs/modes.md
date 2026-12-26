# Flight modes

![Twelve flight modes, what each holds](media/modes.svg)

A mode decides what the six demands are. The board never has two modes at once: the mode is the one value every stage of
the loop reads. Three groups matter on the water. The modes that hold a state (STABILIZE, DEPTH_HOLD, POS_HOLD) are
what a vehicle flies in. SURFACE is where a failsafe ends. AUTO is where the companion's movements run.

## Which mode for which job

| job | mode | why |
|---|---|---|
| hold a heading and attitude | STABILIZE | the angle loop, with no depth hold |
| hold a depth | DEPTH_HOLD | the Bar30 depth loop on top of STABILIZE |
| hold a place over the floor | POS_HOLD | DEPTH_HOLD plus the camera's floor speed. It is refused without a fresh camera |
| a companion move | AUTO | the movement primitives, braked on the board. Other modes refuse them |
| come up, whatever happened | SURFACE | translation is zeroed and the hull ascends. A failsafe ends here |

**Warning:** SURFACE is a destination, not a hold. Commands sent after it are refused until the hull is disarmed or the
latch is released. The same rule keeps a companion from driving a surfacing hull.

The tuning modes (AUTOTUNE, MOTOR_DETECT, MOTOR_TUNE) spin the thrusters and are for the bench and for a controlled
pool day, with a person on the kill switch.

Source: `include/state_types.h` (`FlightMode`), `src/tasks/task_control_loop.cpp` (what each mode drives).
