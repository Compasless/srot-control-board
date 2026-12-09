import math
from pathlib import Path
import struct
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
from icm_vibration import analyze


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


if __name__ == "__main__":
    unittest.main()
