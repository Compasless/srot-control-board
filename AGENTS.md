# AGENTS.md — srot-control-board (firmware "Hengla")

Instructions for AI agents and developers working in this repo. A matching file exists in each
sibling repo; the **Shared invariants** below preserve the same protocol guarantees.

---

## What this repo is

The **SROT** control board firmware: an **ESP32** flight core and an **RP2350 Pico** thruster and
RPM co-processor. The vehicle is **Arati**: seven thrusters, `FRAME_CLASS` 4, image
`esp32-icm-arati`. The board speaks **MAVLink 2** as sysid/compid **1/1** over **USB serial at
115200** and owns every real-time loop at **500 Hz**: attitude, depth, thrust allocation, the AUTO
primitives, arming and all failsafes.

Before a pull request run `./hengla check`; for a change that should not alter behaviour, also
`./hengla same`; for anything on the wire, `./hengla arati`.

Read `ARCHITECTURE.md` first, then `ALGORITHMS.md`. `docs/AUDIT.md` is the record of what has
already gone wrong — read it before assuming a piece of oddly-shaped code is accidental.

## Where it sits

```
Raspberry Pi 5, "Kutum" ──USB serial 115200──  SROT board  ──1 Mbaud UART──  RP2350 Pico ── 7 ESCs
  (arati_ws: ROS 2,                             (this repo)                   (thruster/RPM)
   vision, missions)                                 │
                                                     └── LoRa ── Bondor GCS (srot-ground-station)
```

On the vehicle `mavlink-router` holds the serial port and shares it; one owner per port. Bondor is
a parallel, independent link, not in the control path.

**The division of labour is deliberate:** the companion does perception and mission logic; this
board does all control. `docs/VISION_API.md` is the vision half: Arati
says what its cameras see, the board keeps where it stands and flies to it.

## Companion documents

| File | What it is |
|---|---|
| `COMPANION_COMMS.md` | the wire protocol the companion codes against: **treat as a contract** |
| `docs/THRUSTER_MAP.md` | outputs, positions and signs |
| `docs/AUDIT.md` | every defect found; comments cite it as R1, R2, ... |
| `docs/README.md` | everything else, one line each |

A dated record (a hand-off, a finding, a run sheet) goes in `docs/history/`, never in the root.
`test/host/test_docs.py` holds that and every link.

---

## Shared invariants (co-owned protocol guarantees)

These are **co-owned across repos**. Changing one unilaterally breaks a partner silently — no
exception is raised, the vehicle just behaves wrong.

1. **The wire constants are frozen unless changed on both sides in the same PR.**
   `MAV_CMD_SROT_MOVE = 31000`; the `SROT_MOVE` p1 type codes and their ordering; the
   `FlightMode` integers; `PCA_RELAY_BASE_CH = 8`; `MAVLINK_BAUD = 115200`;
   `GCS_FAILSAFE_MS = 5000`.
   the ROS workspace mirrors all of these in `fc/srot_protocol.py` and has a test
   (`test_srot_protocol_drift.py`) that **reads this repo's headers directly** and fails on
   divergence. That test is the safety net — do not defeat it, and do expect it to catch you.

2. **`movement::Type` is append-only.** The wire mapping is `mv_type = wire + 1`, so inserting
   a value silently renumbers every verb after it — `forward` would become `strafe`. Add at the
   end and raise the bound in `mav_commands.cpp` in the same commit.

3. **Every command reaches exactly one terminal ACK.** `ACCEPTED` / `CANCELLED` / `FAILED` /
   `DENIED`, plus `TEMPORARILY_REJECTED` on a mutex miss. `IN_PROGRESS` is not terminal. A
   companion action client that never receives a terminal result **hangs**, which is worse
   than any error.
   *Held again as of 2026-08-01 (`AUDIT.md` R35).* It was violated on a mid-move failsafe for
   two days. Two things make it hold, and both must stay: AUTO being displaced ends the move
   (`movement::cancel()`, **not** `abort()` — abort parks in a brake phase that only advances
   inside the AUTO branch you just left), and the `mv_*` publish is **unconditional**, so the
   falling edge that latches `mv_done_seq` is observable from outside AUTO. Re-gating that
   publish on the mode would silently reintroduce the hang.

4. **Depth sign: `VFR_HUD.alt` is negative below the surface.** Positive-down internally is
   fine; the wire convention is what matters. The whole companion stack compares depth against
   negative constants, so a sign flip does not error — it silently disables every depth guard.

5. **A heartbeat ≥ 1 Hz is mandatory** or this board surfaces after `GCS_FAILSAFE_MS`.

6. **Never break the contract to fix a bug.** If the right fix changes the wire, say so and
   coordinate — do not add a compensating hack on one side. Both codebases are in active
   development; a clean change on both sides is cheaper than a workaround that outlives its
   reason.

---

## Rules specific to this repo

**Safety-first ordering.** The in-loop precedence is: safety-monitor disarm > failsafe SURFACE
> mode > motor-test override > mixer. Anything new must state where it sits and what
STATUSTEXT the operator sees when it is overridden.

**Any new automatic manoeuvre must be added to all of:** the mode-entry reset, the
ARMED→DISARMED abort list, and the safety-monitor gate list. Omitting the abort entry means a
panic-disarm mid-manoeuvre resumes on re-arm — see the comment in `task_control_loop.cpp`
explaining exactly that bug.

**Every external input gets the freshness triple** — `value` + `stamp_ms` + `valid`, with a
staleness window and a defined degraded behaviour. `ESPNOW_STALE_MS`, `DEPTH_STALE_MS`,
`PICO_LINK_TIMEOUT_MS`, `GCS_FAILSAFE_MS` are the precedents. A stale input that keeps being
used is the recurring bug class in this codebase.

**Core discipline.** Core 0 = comms/UI; Core 1 = sensors/control/DShot. Core 1 must not write
UART0 (use `queueStatusText()`) and must not touch flash. Never nest `StateLock`s. Real-time
callers use short timeouts and skip the cycle on a miss.

**NaN is a real attacker here.** Every MAVLink entry point must reject non-finite values —
there are three now (`dispatchCommand`, `onParamSet`, and any new message handler), and
`constrain(NaN,…)` returns NaN, which reaches `(int16_t)NaN` on an armed thruster.

**Do not bump `PARAM_DEFAULTS_VER` to add a parameter.** Adding is free — an absent NVS key
falls back to its default. A bump discards all user tuning and has already cost four pool
sessions.

**Docs are part of the change.** This repo's docs have drifted from the code repeatedly
(`ARCHITECTURE.md` still claimed an ArduSub identity that was deleted; parameter counts and
defaults are quoted wrong in three files). If you change behaviour, fix the doc in the same
commit. When a doc and the code disagree, **the code is ground truth** — fix the doc, never
"fix" the code to match a stale claim.

**Deferred, not forgotten** (`AUDIT.md`): the Pico e-stop fails *permissive*; the LoRa mission
upload has no CRC. Neither is on the ROS↔board path, but do not let them decay further.

---

## Who works here

Fahim and Rakibul both maintain this firmware, Bondor, the ESC tools and `arati_ws`, each with full
authority to change any of them. What keeps two people and their agents in step:

- **Every change is a pull request**, merged with this repository's checks green. Sign, unit and
  contract errors between two repositories are what this system keeps producing, and a diff is
  where they are caught.
- **A shared constant changes on both sides together.** `test_srot_protocol_drift.py` in `arati_ws`
  reads this tree to prove they still agree.
- **Look at the open pull requests before moving or deleting a file.** Do not rewrite someone
  else's branch.
- Say plainly in the pull request what you could **not** verify.

---

## When your change crosses a repo boundary

1. Say so explicitly in the commit message, naming the other repo.
2. Update `COMPANION_COMMS.md` — it is the contract the companion codes against.
3. Expect the ROS workspace's drift test to fail until its mirror is updated; that is the design.
4. If it changes a parameter's meaning or units, note whether existing tuning survives.

## Commit attribution

Use the configured human author/committer identity. Do not add AI assistants as
commit co-authors or repository contributors. Preserve human contributors' credit.
