#!/usr/bin/env python3
"""Qualify ICM acquisition and optionally BNO-referenced control on the bench."""

import argparse
import json
import math
from pathlib import Path
import time

REQUIRED = {"ICM_N", "ICM_OK", "ICM_MISS", "ICM_IO", "ICM_AGE"}
GAP_FIELDS = {"ICM_GAP", "ICM_LATE"}
COUNTERS = {"ICM_N", "ICM_MISS", "ICM_IO", "ICM_LATE", "ICM_CTL_LO"}
CONTROL_FIELDS = {"ICM_CTRL", "ICM_REF", "ICM_CTL_LO"}
FLAGS = {"ICM_OK", "ICM_CTRL", "ICM_REF"}
STALL_COUNTERS = {
    "ICM_EDGE": "data_ready_edges",
    "ICM_REINIT": "sensor_restarts",
    "ICM_ST_RDY": "stall_probe_data_ready",
    "ICM_ST_0": "stall_probe_no_data_ready",
    "ICM_ST_IO": "stall_probe_transfer_failure",
}
ACQUISITION_COUNTERS = {
    "ICM_SKIP": "late_read_starts",
    "ICM_DEFER": "bus_admission_deferrals",
    "ICM_OVR": "superseded_reads",
    "ICM_ARM_LK": "arm_snapshot_misses",
}
MAXIMA = {"ICM_AGE", "ICM_GAP", "ICM_TASK", "ICM_BNO", "ICM_BARO"}
TIMING_COUNTERS = COUNTERS | STALL_COUNTERS.keys() | ACQUISITION_COUNTERS.keys()
FIELDS = REQUIRED | GAP_FIELDS | MAXIMA | CONTROL_FIELDS | TIMING_COUNTERS
FRESHNESS_MS = 20
MINIMUM_RATE_HZ = 190
MINIMUM_DURATION_MS = 20000
MAX_REPORT_INTERVAL_MS = 1500


def snapshots(rows):
    """Assemble complete snapshots and unwrap the controller's millisecond clock."""
    groups = {}
    origin = None
    previous_time = 0
    for _, stamp, name, value in rows:
        if name not in FIELDS:
            continue
        if (type(stamp) is not int or not 0 <= stamp <= 0xffffffff or
                not math.isfinite(value) or value < 0 or
                (name in TIMING_COUNTERS and int(value) != value) or
                (name in FLAGS and value not in (0, 1))):
            raise ValueError(f"Invalid {name} timing telemetry")
        if origin is None:
            origin = stamp
        elapsed = (stamp - origin) & 0xffffffff
        if elapsed < previous_time or elapsed >= 0x80000000:
            raise ValueError("Controller clock restarted or timing rows are unordered")
        previous_time = elapsed
        frame = groups.setdefault(elapsed, {})
        if name in frame and frame[name] != value:
            raise ValueError(f"Conflicting {name} values in one snapshot")
        frame[name] = value
    return [(stamp, frame) for stamp, frame in groups.items() if REQUIRED <= frame.keys()]


def summarize(rows, skip_seconds=5, require_control=False):
    if not math.isfinite(skip_seconds) or skip_seconds < 0:
        raise ValueError("Skip time must be finite and nonnegative")
    recorded = snapshots(rows)
    frames = [(stamp, frame) for stamp, frame in recorded if stamp >= skip_seconds * 1000]
    if len(frames) < 2:
        raise ValueError("Need at least two complete ICM timing snapshots after the startup interval")

    has_gaps = all(GAP_FIELDS <= frame.keys() for _, frame in frames)
    counters = {"ICM_N", "ICM_MISS", "ICM_IO"}
    if has_gaps:
        counters.add("ICM_LATE")
    has_control = all(CONTROL_FIELDS <= frame.keys() for _, frame in frames)
    if has_control:
        counters.add("ICM_CTL_LO")
    stall_counters = set(STALL_COUNTERS).intersection(*(frame.keys() for _, frame in frames))
    acquisition_counters = set(ACQUISITION_COUNTERS).intersection(*(frame.keys() for _, frame in frames))
    counters |= stall_counters | acquisition_counters
    for (_, earlier), (_, later) in zip(frames, frames[1:]):
        if any(later[key] < earlier[key] for key in counters):
            raise ValueError("An ICM timing counter reset within the measurement window")
        if any(later[key] < earlier[key] for key in MAXIMA & earlier.keys() & later.keys()):
            raise ValueError("An ICM timing maximum reset within the measurement window")
    first_ms, first = frames[0]
    last_ms, last = frames[-1]
    duration_ms = last_ms - first_ms
    accepted = int(last["ICM_N"] - first["ICM_N"])
    rate_hz = accepted * 1000 / duration_ms
    stale = sum(frame["ICM_OK"] == 0 for _, frame in frames)
    report_interval = max(b - a for (a, _), (b, _) in zip(frames, frames[1:]))
    late = int(last["ICM_LATE"] - first["ICM_LATE"]) if has_gaps else None
    max_age = last["ICM_AGE"]
    max_gap = last["ICM_GAP"] if has_gaps else None

    reasons = []
    if duration_ms < MINIMUM_DURATION_MS:
        reasons.append("Measurement window shorter than 20 seconds")
    if rate_hz < MINIMUM_RATE_HZ:
        reasons.append("Accepted sample rate below 190 Hz")
    if report_interval > MAX_REPORT_INTERVAL_MS:
        reasons.append("A telemetry interval exceeded 1.5 seconds")
    if stale:
        reasons.append("ICM freshness was false in the measurement window")
    if max_age >= FRESHNESS_MS:
        reasons.append("Published sample age reached 20 ms since boot")
    if not has_gaps:
        reasons.append("Capture lacks accepted-sample gap telemetry")
    elif late or max_gap >= FRESHNESS_MS:
        reasons.append("An accepted-sample interval reached 20 ms")
    control = None
    if has_control:
        control = {
            "invalid_attitude_snapshots": sum(f["ICM_CTRL"] == 0 for _, f in frames),
            "invalid_reference_snapshots": sum(f["ICM_REF"] == 0 for _, f in frames),
            "loss_events": int(last["ICM_CTL_LO"] - first["ICM_CTL_LO"]),
            "loss_events_before_window": int(first["ICM_CTL_LO"]),
        }
    if require_control:
        if control is None:
            reasons.append("Capture lacks combined ICM attitude and BNO tilt telemetry")
        elif any(control.values()):
            reasons.append("Combined ICM attitude and BNO tilt did not stay valid")
    return {
        "result": "fail" if reasons else "pass",
        "scope": "acquisition_and_control" if require_control else "acquisition",
        "control": control,
        "duration_seconds": duration_ms / 1000,
        "accepted_samples": accepted,
        "accepted_hz": round(rate_hz, 3),
        "stale_snapshots": stale,
        "max_telemetry_interval_ms": report_interval,
        "max_published_age_since_boot_ms": max_age,
        "max_accepted_sample_gap_since_boot_ms": max_gap,
        "late_intervals": late,
        "missed_edges": int(last["ICM_MISS"] - first["ICM_MISS"]),
        "io_errors": int(last["ICM_IO"] - first["ICM_IO"]),
        "acquisition_diagnostics": {label: int(last[name] - first[name])
                                    for name, label in ACQUISITION_COUNTERS.items() if name in acquisition_counters},
        "stall_diagnostics": {label: int(last[name] - first[name])
                              for name, label in STALL_COUNTERS.items() if name in stall_counters},
        "max_sensor_task_interval_since_boot_ms": last.get("ICM_TASK"),
        "max_bno_poll_since_boot_ms": last.get("ICM_BNO"),
        "max_bar30_poll_since_boot_ms": last.get("ICM_BARO"),
        "reasons": reasons,
    }


def capture(device, seconds):
    import serial
    from pymavlink.dialects.v20 import ardupilotmega as mav

    if not math.isfinite(seconds) or seconds <= 0:
        raise ValueError("Capture duration must be positive and finite")
    port = serial.Serial(baudrate=115200, timeout=.1)
    port.port = device
    port.dtr = port.rts = False
    rows = []
    last_heartbeat = None
    parser = mav.MAVLink(None)
    parser.robust_parsing = True
    with port:
        start = time.monotonic()
        while time.monotonic() - start < seconds:
            data = port.read(max(1, min(port.in_waiting, 512)))
            for msg in parser.parse_buffer(data) or ():
                if msg.get_srcSystem() != 1 or msg.get_srcComponent() != 1:
                    continue
                now = time.monotonic()
                kind = msg.get_type()
                if kind == "HEARTBEAT":
                    if msg.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED:
                        raise ValueError("SROT reported armed during timing capture")
                    last_heartbeat = now
                elif (kind == "NAMED_VALUE_FLOAT" and msg.name in FIELDS and
                      last_heartbeat is not None and now - last_heartbeat <= 2):
                    rows.append([now - start, msg.time_boot_ms, msg.name, msg.value])
    if last_heartbeat is None:
        raise ValueError(f"No disarmed SROT heartbeat received on {device}")
    if time.monotonic() - last_heartbeat > 2:
        raise ValueError("SROT heartbeat was lost before the end of the timing capture")
    return {"rows": rows}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--skip", type=float, default=5,
                        help="seconds before measuring rates and readiness snapshots (boot maxima still apply)")
    parser.add_argument("--require-control", action="store_true",
                        help="require continuous valid ICM attitude with accepted BNO tilt")
    commands = parser.add_subparsers(dest="command", required=True)
    record = commands.add_parser("capture", help="record and summarize a disarmed controller")
    record.add_argument("port")
    record.add_argument("file", type=Path)
    record.add_argument("--seconds", type=float, default=65)
    offline = commands.add_parser("report", help="summarize a saved capture")
    offline.add_argument("file", type=Path, help="JSON with [elapsed_s, boot_ms, name, value] rows")
    args = parser.parse_args()
    try:
        if args.command == "capture":
            if args.file.exists():
                raise ValueError(f"{args.file} already exists")
            data = capture(args.port, args.seconds)
            with args.file.open("x", encoding="utf-8") as output:
                json.dump(data, output, indent=2)
                output.write("\n")
        else:
            data = json.loads(args.file.read_text(encoding="utf-8"))
        report = summarize(data["rows"], args.skip, args.require_control)
    except (ImportError, KeyError, OSError, TypeError, ValueError) as error:
        parser.exit(1, f"{error}\n")
    print(json.dumps(report, indent=2))
    return int(report["result"] != "pass")


if __name__ == "__main__":
    raise SystemExit(main())
