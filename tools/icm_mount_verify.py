#!/usr/bin/env python3
"""Verify body-rate directions on a disarmed, output-isolated ICM build."""

import argparse
import json
import math
from pathlib import Path
import time

AXIS = {"roll": 0, "pitch": 1, "yaw": 2}
READY = {"ICM_CTRL", "ICM_REF", "ICM_CTL_LO"}
MIN_RATE = .18  # rad/s, enough to distinguish motion from gyro noise
MAX_OFF_AXIS = .55


class Evidence:
    def __init__(self):
        self.heartbeats = 0
        self.origin = None
        self.last_stamp = 0
        self.rates = {"ATTITUDE": {}, "SCALED_IMU2": {}}
        self.readiness = {}

    def accept(self, message):
        if (message.get_srcSystem(), message.get_srcComponent()) != (1, 1):
            return
        kind = message.get_type()
        if kind == "HEARTBEAT":
            if message.base_mode & 128:
                raise ValueError("SROT reported armed during the mounting check")
            self.heartbeats += 1
            return
        if kind not in self.rates and (kind != "NAMED_VALUE_FLOAT" or message.name not in READY):
            return
        if self.origin is None:
            self.origin = message.time_boot_ms
        stamp = (message.time_boot_ms - self.origin) & 0xffffffff
        if stamp < self.last_stamp or stamp >= 0x80000000:
            raise ValueError("Controller clock restarted or telemetry arrived out of order")
        self.last_stamp = stamp
        if kind == "NAMED_VALUE_FLOAT":
            snapshot = self.readiness.setdefault(stamp, {})
            snapshot[message.name] = message.value
            return
        if kind == "ATTITUDE":
            vector = (message.rollspeed, message.pitchspeed, message.yawspeed)
        else:
            vector = (message.xgyro / 1000, message.ygyro / 1000, message.zgyro / 1000)
        if not all(math.isfinite(value) for value in vector):
            raise ValueError(f"Invalid gyro in {kind}")
        self.rates[kind][stamp] = vector

    def report(self, axis):
        if self.heartbeats < 2:
            raise ValueError("The recording needs at least two disarmed heartbeats")
        snapshots = [(stamp, values) for stamp, values in self.readiness.items()
                     if values.keys() == READY]
        if len(snapshots) < 2 or any(values["ICM_CTRL"] != 1 or values["ICM_REF"] != 1
                                     for _, values in snapshots):
            raise ValueError("Capture after the ICM controller and BNO reference are ready")
        losses = {values["ICM_CTL_LO"] for _, values in snapshots}
        if len(losses) != 1 or not all(math.isfinite(n) and n >= 0 and int(n) == n for n in losses):
            raise ValueError("ICM controller or reference readiness changed during capture")
        stamps = [stamp for stamp, _ in snapshots]
        if any(new - old > 1500 for old, new in zip(stamps, stamps[1:])):
            raise ValueError("ICM readiness snapshots have a gap")

        index = AXIS[axis]
        body = self.rates["ATTITUDE"]
        reference = self.rates["SCALED_IMU2"]
        if any(stamp not in reference and math.hypot(*rate) >= MIN_RATE
               for stamp, rate in body.items()):
            raise ValueError("Missing BNO gyro for a moving ICM snapshot")
        motion = {1: [], -1: []}
        differences = []
        for stamp, bno in reference.items():
            if max(map(abs, bno)) < MIN_RATE:
                if stamp in body and math.dist(body[stamp], bno) > .13:
                    raise ValueError("ICM and BNO rates disagree near rest")
                continue
            if abs(bno[index]) < MIN_RATE or off_axis(bno, index) > MAX_OFF_AXIS * abs(bno[index]):
                raise ValueError(f"BNO detected motion away from the requested {axis} axis")
            if stamp not in body:
                raise ValueError("Missing ICM attitude for a moving BNO snapshot")
            icm = body[stamp]
            if icm[index] * bno[index] <= 0:
                raise ValueError(f"ICM and BNO {axis} rates have opposite signs")
            if off_axis(icm, index) > MAX_OFF_AXIS * abs(icm[index]):
                raise ValueError(f"ICM motion is away from the requested {axis} axis")
            error = math.dist(icm, bno)
            if error > max(.13, .45 * math.hypot(*bno)):
                raise ValueError(f"ICM and BNO rates disagree by {error:.3f} rad/s")
            differences.append(error)
            direction = 1 if bno[index] > 0 else -1
            motion[direction].append(stamp)

        positive, negative = motion[1], motion[-1]
        if any(len(group) < 5 or group[-1] - group[0] < 350 for group in (positive, negative)):
            raise ValueError(f"Need sustained positive and negative {axis} motions")
        if positive[-1] >= negative[0]:
            raise ValueError(f"Move in the positive {axis} direction first, then return once")
        if stamps[0] >= positive[0] or stamps[-1] <= negative[-1]:
            raise ValueError("Record a still period before and after motion to bracket readiness")
        return {"result": "pass", "axis": axis, "positive_pairs": len(positive),
                "negative_pairs": len(negative), "max_rate_difference_rad_s": round(max(differences), 4)}


def off_axis(rate, axis):
    return math.hypot(*(value for index, value in enumerate(rate) if index != axis))


def replay(reader, evidence, decoder):
    for chunk in iter(lambda: reader.read(4096), b""):
        for message in decoder.parse_buffer(chunk) or ():
            evidence.accept(message)


def capture(port_name, baud, seconds, path, evidence, decoder):
    import serial

    port = serial.Serial(baudrate=baud, timeout=.1)
    port.port, port.dtr, port.rts = port_name, False, False
    with port, path.open("xb") as output:
        start = last_heartbeat = time.monotonic()
        print("Recording motion. Start still, turn in the positive direction, then return once.", flush=True)
        while time.monotonic() - start < seconds:
            data = port.read(max(1, min(port.in_waiting, 4096)))
            output.write(data)
            count = evidence.heartbeats
            for message in decoder.parse_buffer(data) or ():
                evidence.accept(message)
            now = time.monotonic()
            if evidence.heartbeats != count:
                last_heartbeat = now
            if now - last_heartbeat > 2:
                raise ValueError("No recent disarmed SROT heartbeat")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    record = commands.add_parser("capture", help="record and score live USB telemetry")
    record.add_argument("port")
    record.add_argument("--baud", type=int, choices=(115200, 1000000), default=1000000)
    record.add_argument("--seconds", type=float, default=12)
    offline = commands.add_parser("report", help="score a saved raw MAVLink recording")
    for command in (record, offline):
        command.add_argument("axis", choices=AXIS)
        command.add_argument("file", type=Path)
    args = parser.parse_args()
    try:
        from pymavlink.dialects.v20 import ardupilotmega

        decoder = ardupilotmega.MAVLink(None)
        decoder.robust_parsing = True
        evidence = Evidence()
        if args.command == "capture":
            if not math.isfinite(args.seconds) or args.seconds <= 0:
                raise ValueError("Capture duration must be finite and positive")
            if args.file.exists():
                raise ValueError(f"{args.file} already exists")
            capture(args.port, args.baud, args.seconds, args.file, evidence, decoder)
        else:
            with args.file.open("rb") as file:
                replay(file, evidence, decoder)
        print(json.dumps(evidence.report(args.axis), indent=2))
    except (ImportError, OSError, ValueError) as exc:
        parser.exit(1, f"{exc}\n")


if __name__ == "__main__":
    main()
