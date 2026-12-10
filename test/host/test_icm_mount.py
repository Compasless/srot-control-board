import json
import math
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
from icm_mount import BenchSamples, FIELDS, GRAVITY, POSES, acceleration_offset, load_poses, solve, unit


def matrix(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return ((cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr),
            (sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr),
            (-sp, cp*sr, cp*cr))


def make_capture(transform, bias=(0, 0, 0)):
    result = {}
    chip_axes = tuple(zip(*transform))
    for pose, body in POSES.items():
        accel = tuple(GRAVITY*sum(x*y for x, y in zip(axis, body)) + offset
                      for axis, offset in zip(chip_axes, bias))
        result[pose] = [[.002, -.007, .011, *accel] for _ in range(10)]
    return result


class MountTest(unittest.TestCase):
    def assertRotation(self, expected, measured):
        actual = matrix(*map(math.radians, measured))
        for a_row, e_row in zip(actual, expected):
            for a, e in zip(a_row, e_row):
                self.assertAlmostEqual(a, e, places=6)

    def test_mount_with_offset_and_euler_singularities(self):
        for angles in ((22, -37, 141), (180, 0, 0), (30, 90, 46), (-20, -90, 81)):
            with self.subTest(angles=angles):
                expected = matrix(*map(math.radians, angles))
                bias = (.21, -.18, .09)
                measured, errors, offset = solve(make_capture(expected, bias))
                self.assertRotation(expected, measured)
                self.assertLess(max(errors.values()), .001)
                for a, b in zip(offset, bias):
                    self.assertAlmostEqual(a, b)

    def test_reject_bad_capture(self):
        expected = matrix(0, 0, 0)
        poses = make_capture(expected)
        poses["top_down"], poses["bottom_down"] = poses["bottom_down"], poses["top_down"]
        with self.assertRaisesRegex(ValueError, "Inconsistent poses"):
            solve(poses)
        poses = make_capture(expected)
        poses["top_down"][0][0] = .4
        with self.assertRaisesRegex(ValueError, "stationary samples"):
            solve(poses)
        poses = make_capture(expected)
        poses["top_down"][0][3] = 1
        with self.assertRaisesRegex(ValueError, "direction varied"):
            solve(poses)
        poses.pop("left_down")
        with self.assertRaisesRegex(ValueError, "six labeled"):
            solve(poses)

    def test_offset_fit_with_uneven_pose_angles(self):
        bias = (.31, -.17, .14)
        transform = matrix(.37, -.50, .76)
        poses = {}
        # Every pose is tilted slightly towards the same direction. Their
        # mean includes a gravity component even though the true bias is fixed.
        for pose, body in POSES.items():
            direction = unit(tuple(x+y for x, y in zip(body, (.04, .01, -.03))))
            chip = (sum(x*y for x, y in zip(axis, direction)) for axis in zip(*transform))
            poses[pose] = tuple(GRAVITY * x + y for x, y in zip(chip, bias))
        center = tuple(sum(axis)/len(poses) for axis in zip(*poses.values()))
        self.assertGreater(math.dist(center, bias), .25)
        self.assertLess(math.dist(acceleration_offset(poses), bias), 1e-6)
        poses["right_down"] = poses["front_down"]
        poses["left_down"] = poses["rear_down"]
        with self.assertRaisesRegex(ValueError, "independent opposing"):
            acceleration_offset(poses)
        base = {pose: tuple(GRAVITY*a + b for a, b in zip(direction, (1.1, 0, 0)))
                for pose, direction in POSES.items()}
        with self.assertRaisesRegex(ValueError, "exceeds 1"):
            acceleration_offset(base)

    def test_combines_independent_pose_captures(self):
        transform = matrix(.2, -.6, 1.2)
        all_poses = make_capture(transform)
        with tempfile.TemporaryDirectory() as directory:
            files = []
            for pose, samples in all_poses.items():
                file = Path(directory) / f"{pose}.json"
                file.write_text(json.dumps({"poses": {pose: samples}}), encoding="utf-8")
                files.append(file)
            self.assertRotation(transform, solve(load_poses(files[::-1]))[0])
            with self.assertRaisesRegex(ValueError, "duplicate pose"):
                load_poses(files + files[:1])
            with self.assertRaisesRegex(ValueError, "six labeled"):
                solve(load_poses(files[:-1]))
            files[0].write_text('{"poses":{"unknown":[]}}', encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "expected labeled"):
                load_poses(files)

    def test_snapshot_pairing_and_repeated_count(self):
        bench = BenchSamples()
        sample = (.01, .02, .03, 0, 0, -GRAVITY)

        def group(stamp, count, fresh):
            out = [bench.add(stamp, key, value)
                   for key, value in zip(FIELDS, (fresh, count, *sample))]
            self.assertTrue(all(value is None for value in out[:-1]))
            return out[-1]

        for key, value in zip(FIELDS[:-1], (1, 4, *sample)):
            self.assertIsNone(bench.add(100, key, value))
        self.assertIsNone(bench.add(200, FIELDS[-1], sample[-1]))
        self.assertEqual(group(300, 5, 1), sample)
        self.assertIsNone(group(400, 5, 1))
        self.assertIsNone(group(500, 6, 0))
        self.assertEqual(group(600, 7, 1), sample)
        with self.assertRaisesRegex(ValueError, "counter reset"):
            group(50, 1, 1)


if __name__ == "__main__":
    unittest.main()
