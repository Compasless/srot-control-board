#!/usr/bin/env python3
"""Measure the ICM chip-to-body rotation using six stationary hull poses."""

import argparse
import json
import math
from pathlib import Path
import time

GRAVITY = 9.80665
REQUIRED_SAMPLES = 8
POSES = {
    # At rest the accelerometer measures specific force opposite gravity.
    "front_down": (-1, 0, 0),
    "rear_down": (1, 0, 0),
    "right_down": (0, -1, 0),
    "left_down": (0, 1, 0),
    "bottom_down": (0, 0, -1),
    "top_down": (0, 0, 1),
}
FIELDS = ("ICM_OK", "ICM_N", "ICM_GX", "ICM_GY", "ICM_GZ", "ICM_AX", "ICM_AY", "ICM_AZ")


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def unit(vector):
    norm = math.sqrt(dot(vector, vector))
    if not math.isfinite(norm) or norm <= 0:
        raise ValueError("Invalid acceleration direction")
    return tuple(x / norm for x in vector)


def angular_error(a, b):
    return math.degrees(math.acos(min(1, max(-1, dot(unit(a), unit(b))))))


def stationary(row):
    if len(row) != 6 or not all(math.isfinite(x) for x in row):
        return False
    gyro, accel = row[:3], row[3:]
    return dot(gyro, gyro) <= .055**2 and (.90 * GRAVITY)**2 <= dot(accel, accel) <= (1.10 * GRAVITY)**2


def pose_mean(samples, pose):
    if len(samples) < REQUIRED_SAMPLES or not all(stationary(row) for row in samples):
        raise ValueError(f"{pose}: need {REQUIRED_SAMPLES} fresh stationary samples")
    mean = tuple(sum(axis) / len(samples) for axis in zip(*(row[3:] for row in samples)))
    spread = max(angular_error(mean, row[3:]) for row in samples)
    if spread > 1.5:
        raise ValueError(f"{pose}: acceleration direction varied by {spread:.1f} deg")
    return mean


def rotation_matrix(pairs):
    # Solve q*[0, chip] = [0, body]*q for a unit quaternion. The residual is
    # linear in q. Shift its normal matrix so its least eigenvector is dominant.
    rows = []
    for chip, body in pairs:
        x, y, z = (a + b for a, b in zip(chip, body))
        dx, dy, dz = (a - b for a, b in zip(chip, body))
        rows.extend(((0, -dx, -dy, -dz), (dx, 0, z, -y),
                     (dy, -z, 0, x), (dz, y, -x, 0)))
    normal = [[sum(r[i] * r[j] for r in rows) for j in range(4)] for i in range(4)]
    shift = sum(normal[i][i] for i in range(4))
    shifted = [[(shift if i == j else 0) - normal[i][j] for j in range(4)] for i in range(4)]
    candidates = []
    for axis in range(4):
        q = tuple(float(i == axis) for i in range(4))
        for _ in range(80):
            q = unit(tuple(dot(row, q) for row in shifted))
        candidates.append(q)
    w, x, y, z = min(candidates, key=lambda q: sum(dot(row, q)**2 for row in rows))
    return (
        (1 - 2*(y*y + z*z), 2*(x*y - w*z), 2*(x*z + w*y)),
        (2*(x*y + w*z), 1 - 2*(x*x + z*z), 2*(y*z - w*x)),
        (2*(x*z - w*y), 2*(y*z + w*x), 1 - 2*(x*x + y*y)),
    )


def cross(a, b):
    x, y, z = a
    u, v, w = b
    return (y*w-z*v, z*u-x*w, x*v-y*u)


def acceleration_offset(means):
    # A still accelerometer has the same gravity magnitude in every pose.
    # For an opposing pair, the offset lies on the plane equidistant from
    # the two measured points even when the hull missed the nominal angle.
    pairs = (("front_down", "rear_down"), ("right_down", "left_down"),
             ("bottom_down", "top_down"))
    normals, offsets = [], []
    for first, second in pairs:
        a, b = means[first], means[second]
        normal = unit(tuple(x-y for x, y in zip(a, b)))
        normals.append(normal)
        offsets.append(dot(normal, tuple((x+y)/2 for x, y in zip(a, b))))
    rows = (cross(normals[1], normals[2]), cross(normals[2], normals[0]),
            cross(normals[0], normals[1]))
    volume = dot(normals[0], rows[0])
    if abs(volume) < .90:
        raise ValueError("Acceleration offset needs three independent opposing pose pairs")
    bias = tuple(dot(column, offsets)/volume for column in zip(*rows))
    if dot(bias, bias) > 1:
        raise ValueError("Acceleration offset exceeds 1 m/s²")
    return bias


def solve(poses):
    if not isinstance(poses, dict) or set(poses) != set(POSES):
        raise ValueError("Capture must contain all six labeled hull poses")
    means = {pose: pose_mean(poses[pose], pose) for pose in POSES}
    center = tuple(sum(axis) / len(means) for axis in zip(*means.values()))
    # Centering keeps a common chip offset from skewing the rotation fit.
    # The acceleration offset below uses the gravity norm to account for
    # uneven pose angles rather than assuming the six directions sum to zero.
    pairs = [(unit(tuple(x - b for x, b in zip(means[pose], center))), target)
             for pose, target in POSES.items()]
    matrix = rotation_matrix(pairs)
    errors = {pose: angular_error(tuple(dot(row, chip) for row in matrix), target)
              for pose, (chip, target) in zip(POSES, pairs)}
    worst = max(errors, key=errors.get)
    if errors[worst] > 4:
        raise ValueError(f"Inconsistent poses or axes. {worst} differs by {errors[worst]:.2f} deg")

    x, y, z = matrix
    horizontal = math.hypot(x[0], y[0])
    pitch = math.atan2(-z[0], horizontal)
    if horizontal <= 1e-6:
        roll, yaw = 0.0, math.atan2(-x[1], y[1])
    else:
        roll, yaw = math.atan2(z[1], z[2]), math.atan2(y[0], x[0])
    return tuple(math.degrees(a) for a in (roll, pitch, yaw)), errors, acceleration_offset(means)


class BenchSamples:
    """Accept complete telemetry groups with advancing ICM sample counts."""

    def __init__(self):
        self.stamp = None
        self.values = {}
        self.count = 0

    def add(self, stamp, name, value):
        if name not in FIELDS:
            return None
        if stamp != self.stamp:
            self.stamp, self.values = stamp, {}
        self.values[name] = value
        if len(self.values) != len(FIELDS) or self.values["ICM_OK"] != 1:
            return None
        count = self.values["ICM_N"]
        if not math.isfinite(count) or count < self.count:
            raise ValueError("The ICM sample counter reset during the capture")
        if count == self.count:
            return None
        self.count = count
        return tuple(self.values[key] for key in FIELDS[2:])


def collect_pose(port, pose, bench, mav):
    port.reset_input_buffer()
    parser = mav.MAVLink(None)
    parser.robust_parsing = True
    samples = []
    received_samples = 0
    deadline, last_heartbeat = time.monotonic() + 20, None
    while len(samples) < REQUIRED_SAMPLES and time.monotonic() < deadline:
        data = port.read(max(1, min(port.in_waiting, 4096)))
        for msg in parser.parse_buffer(data) or ():
            if msg.get_srcSystem() != 1 or msg.get_srcComponent() != 1:
                continue
            kind = msg.get_type()
            if kind == "HEARTBEAT":
                if msg.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED:
                    raise ValueError("SROT reported armed during capture")
                last_heartbeat = time.monotonic()
            if kind != "NAMED_VALUE_FLOAT" or last_heartbeat is None:
                continue
            if time.monotonic() - last_heartbeat > 2:
                samples.clear()
                continue
            sample = bench.add(msg.time_boot_ms, msg.name, msg.value)
            if sample is not None:
                received_samples += 1
                if stationary(sample):
                    samples.append(sample)
                else:
                    samples.clear()
    if last_heartbeat is None:
        raise ValueError(f"No disarmed SROT heartbeat received on {port.port}")
    if not received_samples:
        raise ValueError(f"{pose}: no fresh ICM gyro/acceleration telemetry groups")
    pose_mean(samples, pose)
    return samples


def capture(device, baud=115200, single_pose=None):
    import serial
    from pymavlink.dialects.v20 import ardupilotmega as mav

    poses, bench = {}, BenchSamples()
    port = serial.Serial(baudrate=baud, timeout=.1)
    port.port = device
    port.dtr = port.rts = False
    with port:
        for pose in (single_pose,) if single_pose else POSES:
            if single_pose is None:
                input(f"Hold the hull still with its {pose.replace('_', ' ')}. Press Enter to sample. ")
            poses[pose] = collect_pose(port, pose, bench, mav)
    return poses


def load_poses(paths):
    poses = {}
    for path in paths:
        batch = json.loads(path.read_text(encoding="utf-8"))["poses"]
        if not isinstance(batch, dict) or not batch or set(batch) - POSES.keys():
            raise ValueError(f"{path}: expected labeled hull poses")
        for pose, samples in batch.items():
            if pose in poses:
                raise ValueError(f"{path}: duplicate pose {pose}")
            poses[pose] = samples
    return poses


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    record = commands.add_parser("capture", help="collect all six poses interactively")
    single = commands.add_parser("capture-pose", help="record one pose already held by the operator")
    record.add_argument("port")
    single.add_argument("port")
    single.add_argument("pose", choices=POSES)
    for action in (record, single):
        action.add_argument("file", type=Path)
        action.add_argument("--baud", type=int, choices=(115200, 1000000), default=115200)
    fit = commands.add_parser("fit", help="fit the mounting rotation from saved captures")
    fit.add_argument("files", type=Path, nargs="+")
    args = parser.parse_args()
    try:
        if args.command == "fit":
            poses = load_poses(args.files)
        else:
            if args.file.exists():
                raise ValueError(f"{args.file} already exists")
            pose = args.pose if args.command == "capture-pose" else None
            poses = capture(args.port, args.baud, pose)
            with args.file.open("x", encoding="utf-8") as output:
                json.dump({"poses": poses}, output, indent=2)
                output.write("\n")
            if pose:
                print(f"Saved {len(poses[pose])} stationary samples for {pose} to {args.file}")
                return
        angles, errors, bias = solve(poses)
    except (EOFError, ImportError, KeyError, OSError, TypeError, ValueError) as error:
        parser.exit(1, f"{error}\n")
    print("Per-pose error (deg)", ", ".join(f"{pose}={error:.2f}" for pose, error in errors.items()))
    print("Estimated chip-axis acceleration offset (m/s²)", ", ".join(f"{x:.3f}" for x in bias))
    for axis, angle in zip(("ROLL", "PITCH", "YAW"), angles):
        print(f"-D SROT_ICM_{axis}_DEG={angle:.4f}")
    for axis, value in zip("XYZ", bias):
        print(f"-D SROT_ICM_ACCEL_BIAS_{axis}={value:.5f}")


if __name__ == "__main__":
    main()
