# Documents

The references a change must keep true are in the root: [architecture](../ARCHITECTURE.md),
[algorithms](../ALGORITHMS.md), [the companion wire contract](../COMPANION_COMMS.md),
[hardware](../HARDWARE.md) and [parameters](../PARAMETERS.md).

| Document | What it answers |
|---|---|
| [THRUSTER_MAP](THRUSTER_MAP.md) | Which output drives which thruster, and which way is positive |
| [FAILSAFES](FAILSAFES.md) | What makes the board surface or disarm |
| [OUTPUT_PERMISSION](OUTPUT_PERMISSION.md) | When a thruster may turn at all |
| [COMMAND_DISPATCH](COMMAND_DISPATCH.md) | How a command is admitted and answered |
| [PID_TUNING](PID_TUNING.md) | How a gain is changed, and what the pool taught |
| [MOTOR_DETECT_RESULTS](MOTOR_DETECT_RESULTS.md), [MOVEMENT_RESULTS](MOVEMENT_RESULTS.md) | How those two report |
| [SECOND_BOARD_FAULTS](SECOND_BOARD_FAULTS.md) | The power board's fault reports |
| [ESC_FLASHING](ESC_FLASHING.md), [T200_PROFILE](T200_PROFILE.md) | The ESCs, and the older T200 thrusters |
| [HIGH_LEVEL_COMPUTE_INTEGRATION](HIGH_LEVEL_COMPUTE_INTEGRATION.md) | Connecting a ROS workspace other than Arati |
| [VISION_API](VISION_API.md) | What the cameras see, kept as places and flown to |
| [BLUEOS](BLUEOS.md), [VS_ARDUSUB](VS_ARDUSUB.md) | Working beside BlueOS, and why this is not ArduSub |
| [NAV_TIMING_FIELDS](NAV_TIMING_FIELDS.txt) | The fields of the navigation timing report |
| [AUDIT](AUDIT.md) | Every defect found and how it was fixed; comments in `src/` cite it as R1, R2, ... |
| [ROADMAP](ROADMAP.md) | The research behind each decision, and the progress log |
| [history/](history/README.md) | Dated hand-offs and findings, kept as written |

- [control-loop.md](control-loop.md): the 500 Hz tick, its stages and its timers
- [modes.md](modes.md): the twelve flight modes, what each holds and which one for which job
- [trajectories.md](trajectories.md): a drawn line, its curve, its checks and what it needs
- [estimators.md](estimators.md): attitude, depth, speed over the floor, and the board's own model

- [seen-things.md](seen-things.md): how a picture becomes a place, and how the board flies to it
- [parameter-table.md](parameter-table.md): every parameter, its default and what it does, made from the code
- [parameters.md](parameters.md): how a value is saved, and what can wipe it
- [building.md](building.md): the two images, the checks, and the flash commands
- [bench.md](bench.md): the levels a change passes before water
