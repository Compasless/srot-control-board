from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
from icm_timing import summarize


def capture(origin=1000, late=False, legacy=False):
    rows = []
    for i in range(61):
        took_long = late and i >= 20
        fields = {
            "ICM_OK": 1, "ICM_N": 100*i, "ICM_MISS": 0, "ICM_IO": 0,
            "ICM_AGE": 6, "ICM_TASK": 7,
        }
        if not legacy:
            fields["ICM_GAP"] = 25 if took_long else 5
            fields["ICM_LATE"] = int(took_long)
        rows.extend((i*.5, (origin+i*500) & 0xffffffff, name, value)
                    for name, value in fields.items())
    return rows


class TimingTest(unittest.TestCase):
    def test_raw_only_and_hidden_reference_losses_cannot_pass_combined(self):
        rows = capture()
        self.assertEqual(summarize(rows)["result"], "pass")
        self.assertEqual(summarize(rows, require_control=True)["result"], "fail")
        for elapsed, stamp, name, _ in tuple(rows):
            if name == "ICM_OK":
                rows.extend((elapsed, stamp, flag, value)
                            for flag, value in (("ICM_CTRL", 1), ("ICM_REF", 1), ("ICM_CTL_LO", 0)))
        rows.sort(key=lambda row: row[0])
        self.assertEqual(summarize(rows, require_control=True)["result"], "pass")
        failed = [(t, stamp, name, int(t >= 10) if name == "ICM_CTL_LO" else value)
                  for t, stamp, name, value in rows]
        report = summarize(failed, require_control=True)
        self.assertEqual(report["result"], "fail")
        self.assertEqual(report["control"]["loss_events"], 1)
        self.assertEqual(report["control"]["invalid_reference_snapshots"], 0)

        before_window = [(t, stamp, name, int(t >= 2) if name == "ICM_CTL_LO" else value)
                         for t, stamp, name, value in rows]
        report = summarize(before_window, require_control=True)
        self.assertEqual(report["result"], "fail")
        self.assertEqual(report["control"]["loss_events"], 0)
        self.assertEqual(report["control"]["loss_events_before_window"], 1)
        self.assertEqual(report["control"]["invalid_reference_snapshots"], 0)

    def test_clean_timing_across_clock_wrap(self):
        report = summarize(capture(0xffffffff-1000))
        self.assertEqual(report["result"], "pass")
        self.assertEqual(report["duration_seconds"], 25)
        self.assertEqual(report["accepted_hz"], 200)
        self.assertEqual(report["max_accepted_sample_gap_since_boot_ms"], 5)
        self.assertEqual(report["late_intervals"], 0)

    def test_dropout_hidden_between_gcs_refreshes(self):
        report = summarize(capture(late=True))
        self.assertEqual(report["result"], "fail")
        self.assertEqual(report["stale_snapshots"], 0)
        self.assertEqual(report["accepted_hz"], 200)
        self.assertEqual(report["late_intervals"], 1)
        self.assertEqual(report["max_accepted_sample_gap_since_boot_ms"], 25)

    def test_legacy_and_missing_reports_do_not_pass(self):
        report = summarize(capture(legacy=True))
        self.assertIn("Capture lacks accepted-sample gap telemetry", report["reasons"])
        self.assertEqual(report["result"], "fail")
        skipped = [row for row in capture() if not 7 <= row[0] <= 10]
        report = summarize(skipped)
        self.assertEqual(report["result"], "fail")
        self.assertGreater(report["max_telemetry_interval_ms"], 1500)

    def test_stall_counters_are_optional_and_use_the_measurement_window(self):
        rows = capture(late=True)
        for elapsed, stamp, name, _ in tuple(rows):
            if name == "ICM_OK":
                rows.append((elapsed, stamp, "ICM_EDGE", int(elapsed*200)))
                rows.append((elapsed, stamp, "ICM_ST_IO", int(elapsed >= 10)))
                rows.append((elapsed, stamp, "ICM_REINIT", int(elapsed >= 10)))
                rows.append((elapsed, stamp, "ICM_DEFER", int(elapsed * 2)))
                rows.append((elapsed, stamp, "ICM_SKIP", int(elapsed >= 10)))
                rows.append((elapsed, stamp, "ICM_OVR", int(elapsed >= 2)))
        rows.sort(key=lambda row: row[0])
        report = summarize(rows)
        self.assertEqual(report["stall_diagnostics"], {
            "data_ready_edges": 5000, "stall_probe_transfer_failure": 1, "sensor_restarts": 1,
        })
        self.assertEqual(report["acquisition_diagnostics"], {
            "bus_admission_deferrals": 50, "late_read_starts": 1, "superseded_reads": 0,
        })
        self.assertEqual(summarize(capture())["acquisition_diagnostics"], {})

    def test_clock_and_counter_restarts_are_rejected(self):
        rows = capture()
        reset = [(t, stamp, name, 0 if t >= 10 and name == "ICM_N" else v)
                 for t, stamp, name, v in rows]
        with self.assertRaisesRegex(ValueError, "counter reset"):
            summarize(reset)
        with self.assertRaisesRegex(ValueError, "clock restarted"):
            summarize(rows[:200] + rows[:10])


if __name__ == "__main__":
    unittest.main()
