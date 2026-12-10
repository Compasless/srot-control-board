import math
from pathlib import Path
import struct
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
from icm_vibration import analyze, analyze_filter, analyze_tracking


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


class FilterTest(unittest.TestCase):
    def recording(self, missing=False, bypassed=False, irregular=False):
        rows = []
        for i in range(1601):
            if (missing and i == 250) or (irregular and i % 65 == 32):
                continue
            jitter_us = int(400 * math.sin(i * .7)) if irregular else 0
            stamp = i * 5000 + jitter_us
            t = stamp / 1e6
            phase = math.tau * 3 * t
            harmonic = math.cos(math.tau * 40 * t)
            before = math.cos(phase) + 2 * harmonic
            after = math.cos(phase - math.radians(18)) + .2 * harmonic
            sequence = len(rows) + 1 if irregular else i + 1
            rows.append(struct.pack("<QIBBBB6f", 4000 + stamp, sequence, 4,
                                    int(not bypassed), 1, int(not bypassed),
                                    before, 0, 0, before if bypassed else after, 0, 0))
        return b"SROTICM3\x28\x00" + b"".join(rows)

    def test_reports_motion_phase_and_vibration_attenuation(self):
        report = analyze_filter(self.recording(missing=True))
        self.assertEqual(report["usable_windows"], 3)
        self.assertEqual(report["filter_records_missing"], 1)
        roll = report["axes"]["roll"]
        self.assertEqual(roll["motion"]["peak_input_hz"], 3)
        self.assertAlmostEqual(roll["motion"]["gain_db"], 0, delta=.02)
        self.assertAlmostEqual(roll["motion"]["peak_phase_deg"], -18, delta=.02)
        self.assertEqual(roll["vibration"]["peak_input_hz"], 40)
        self.assertAlmostEqual(roll["vibration"]["gain_db"], -20, delta=.02)
        self.assertIsNone(report["axes"]["pitch"]["motion"]["peak_phase_deg"])

    def test_sparse_control_samples_keep_phase_and_attenuation_measurable(self):
        report = analyze_filter(self.recording(irregular=True))
        self.assertEqual(report["usable_windows"], 4)
        self.assertEqual(report["filter_records_missing"], 0)
        roll = report["axes"]["roll"]
        self.assertAlmostEqual(roll["motion"]["peak_phase_deg"], -18, delta=1)
        self.assertAlmostEqual(roll["vibration"]["gain_db"], -20, delta=1)

    def test_matches_acquisition_stamps_independently_of_queue_loss(self):
        blob = self.recording(missing=True)
        # One raw edge matches, one was not observed by the control task,
        # and one falls before the span containing valid filter measurements.
        for stamp in (4000, 4000 + 250 * 5000, 3000):
            blob += struct.pack("<QIBBBB6f", stamp, 1, 1, 0, 0, 0, *([0] * 6))
        report = analyze_filter(blob)
        self.assertEqual(report["acquisition_samples_in_filter_span"], 2)
        self.assertEqual(report["acquisition_samples_without_filter_record"], 1)
        self.assertEqual(report["filter_records_without_acquisition_sample"], 1599)

    def test_output_isolated_bypass_and_corrupt_flags(self):
        blob = self.recording(bypassed=True)
        report = analyze_filter(blob)
        self.assertEqual(report["eligible_records"], 0)
        self.assertEqual(report["usable_windows"], 0)
        changed = bytearray(blob)
        changed[10 + 13] = 1  # Enabling the filter while disarmed is inconsistent.
        with self.assertRaisesRegex(ValueError, "Invalid or unordered"):
            analyze_filter(changed)
        with self.assertRaisesRegex(ValueError, "Need at least two"):
            analyze_filter(recording())

    def test_version_four_requires_same_fully_tracking_sections(self):
        blob = bytearray(self.recording())
        blob[7] = ord("4")
        for index in range(1601):
            # First window has one steady section. Second fades. Third
            # changes membership. Fourth has two fully settled sections.
            flag = (0x11 if index < 400 else 0x01 if index < 800 else
                    0x22 if index < 1000 else 0x33)
            blob[10 + 40 * index + 13] = flag
        report = analyze_filter(blob)
        self.assertEqual(report["usable_windows"], 2)
        self.assertEqual(report["section_windows"], {1: 1, 3: 1})
        blob[10 + 13] = 0x21  # Section 2 claims to track while inactive.
        with self.assertRaisesRegex(ValueError, "Invalid or unordered"):
            analyze_filter(blob)


if __name__ == "__main__":
    unittest.main()
