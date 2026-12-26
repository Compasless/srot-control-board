# The bench: what a change passes before water

![The bench: levels a change passes before water](media/bench.svg)

A change goes up one level at a time, and only when the level below it is green. Each level proves something the one below
cannot, and each says what it still does not prove. Nothing is tested in water that has not passed the desk.

## What each level is for

| level | how | what it proves | what it does not |
|---|---|---|---|
| 1 | `./hengla check` | the logic and the wire, as the code is built on a PC | a board, its timing, its sensors |
| 2 | `test/qemu/boot.sh` | the image starts and runs its loops, in an emulator | the Wi-Fi radio and the SAR ADC are not emulated |
| 3 | a board on USB, no thrusters | the sensors, the parameters, the motor directions | any thrust. Propellers off, always |
| 4 | a board with props, a person on the kill switch | a move, held and braked, on the surface | the first in water is a human decision |
| 5 | the whole vehicle in the pool | the missions, the camera, the floor speed | only reached after levels 1 to 4 are green |

**Key point:** the bench is the one place a fault is cheap. A parameter that is wrong on the desk costs a value; the same one
in the water costs the hull.

Source: `./hengla` (check), `test/qemu/boot.sh`, AGENTS.md (the propeller and kill-switch rules), the pool-day runbook of arati_ws.
