import math
from pathlib import Path
import struct
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
from icm_vibration import analyze, analyze_tracking


def recording(mixed=False, fixed_peak=False, stale=False, dropped=False):
    origin = (1 << 32) - 610_000
    rows = []
    for i in range(2401):
        speed = 18 + 3 * min(i // 400, 5)
        hz = 50 if fixed_peak else 2 * speed
        rate = math.sin(2 * math.pi * hz * i / 200)
        # Place any missing sample within an otherwise qualified plateau.
        if not dropped or i != 680:
            rows.append(struct.pack("<QIBBBB6f", origin + i * 5000, (i - 100) & 0xffffffff,
                                    1, 0, 0, 0, rate, rate / 2, 0, 0, 0, -9.8))
        if i % 10 == 0:
            drive = 3 if mixed else 1
            valid = 0 if stale else drive
            rows.append(struct.pack("<QIBBBB8H8B", origin + i * 5000, 1, 2, valid, drive, 1,
                                    speed * 60, speed * 60 if mixed else 0, *([0] * 6),
                                    10, 10 if mixed else 0, *([0] * 6)))
    return b"SROTICM1\x28\x00" + b"".join(rows)


class VibrationTest(unittest.TestCase):
    def test_finds_tracking_harmonic_with_wrap_and_partial_record(self):
        report = analyze(recording(dropped=True) + b"\x01\x02")
        self.assertEqual([(c["motor"], c["harmonic"]) for c in report["candidates"]], [(1, 2)])
        self.assertEqual(report["coverage"]["gyro_records_missing"], 1)
        self.assertEqual(report["coverage"]["max_gyro_gap_ms"], 10)
        self.assertEqual(report["coverage"]["trailing_bytes"], 2)

    def test_rejects_fixed_peak_mixed_and_stale_evidence(self):
        for kwargs in ({"fixed_peak": True}, {"mixed": True}, {"stale": True}):
            with self.subTest(kwargs=kwargs):
                self.assertEqual(analyze(recording(**kwargs))["candidates"], [])

    def test_rejects_corrupt_type(self):
        blob = bytearray(recording())
        blob[10 + 12] = 9
        with self.assertRaisesRegex(ValueError, "Unknown record type"):
            analyze(blob)

    def test_version_two_keeps_vibration_analysis_and_tracks_each_mode(self):
        first = recording()
        control = [
            struct.pack("<QIBBBB6f", 10_000, 0xffffffff, 3, 0, 1, 1, 1, 0, 0, .5, 0, 0),
            struct.pack("<QIBBBB6f", 20_000, 0, 3, 1, 1, 1, 1, 0, 0, 0, 0, 0),
            struct.pack("<QIBBBB6f", 40_000, 2, 3, 0, 0, 0, 0, 0, 0, 0, 0, 0),
        ]
        blob = b"SROTICM2\x28\x00" + first[10:] + b"".join(control)
        self.assertEqual(analyze(blob), analyze(first))
        report = analyze_tracking(blob)
        self.assertEqual(report["controller_records_missing"], 1)
        self.assertEqual(report["max_controller_gap_ms"], 20)
        self.assertEqual(report["untracked_records"], 1)
        mode, = report["modes"]
        self.assertEqual(mode["mode"], 1)
        roll = mode["axes"]["roll"]
        self.assertAlmostEqual(roll["unlimited_rms_deg_s"], math.degrees(.5), places=3)
        self.assertEqual(roll["allocation_limited_samples"], 1)
        self.assertAlmostEqual(roll["tracking_rms_deg_s"], math.degrees(math.sqrt(.625)), places=3)

    def test_tracking_rejects_v1_and_out_of_order_records(self):
        with self.assertRaisesRegex(ValueError, "Need at least two"):
            analyze_tracking(recording())
        control = struct.pack("<QIBBBB6f", 10, 1, 3, 0, 1, 1, *([0] * 6))
        with self.assertRaisesRegex(ValueError, "unordered"):
            analyze_tracking(b"SROTICM2\x28\x00" + control + control)


if __name__ == "__main__":
    unittest.main()
