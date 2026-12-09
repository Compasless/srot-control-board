#!/usr/bin/env python3
"""Find gyro peaks that track Bluejay RPM in a SROTICM1 SD log."""

import argparse
import json
from pathlib import Path

import numpy as np

HEADER = b"SROTICM1\x28\x00"
RECORD = np.dtype({
    "names": ["stamp", "seq", "kind", "valid", "drive", "armed", "axes", "rpm", "age"],
    "formats": ["<u8", "<u4", "u1", "u1", "u1", "u1", ("<f4", 6), ("<u2", 8), ("u1", 8)],
    "offsets": [0, 8, 12, 13, 14, 15, 16, 16, 32],
    "itemsize": 40,
})
RATE = 200
WINDOW_US = 1_000_000
MAX_SAMPLE_GAP_US = 7500
MAX_RPM_REPORT_GAP_US = 75_000
PEAK_TOLERANCE_HZ = 2


def analyze(blob):
    if not blob.startswith(HEADER):
        raise ValueError("Expected a SROTICM1 log with 40-byte records")
    total, trailing = divmod(len(blob) - len(HEADER), RECORD.itemsize)
    records = np.frombuffer(blob, dtype=RECORD, offset=len(HEADER), count=total)
    if np.any((records["kind"] != 1) & (records["kind"] != 2)):
        raise ValueError("Unknown record type in SROTICM1 stream")
    gyro = records[records["kind"] == 1]
    rpm = records[records["kind"] == 2]
    t = gyro["stamp"].astype(np.int64)
    rt = rpm["stamp"].astype(np.int64)
    seq_delta = np.diff(gyro["seq"])  # unsigned subtraction handles sample-index wrap
    gaps = np.diff(t)
    if len(t) < 2 or np.any(t <= 0) or np.any(np.diff(rt) <= 0) or np.any(gaps <= 0):
        raise ValueError("Need a single ordered boot with at least two ICM samples")
    if (np.any(seq_delta == 0) or np.any(seq_delta > 0x7fffffff) or
            np.any(~np.isfinite(gyro["axes"]))):
        raise ValueError("Invalid ICM sample indices or non-finite sensor values")
    if (np.any(rpm["valid"] & ~rpm["drive"]) or np.any(rpm["armed"] > 1) or
            np.any(rpm["age"] > 50) or np.any(rpm["rpm"] > 32000)):
        raise ValueError("Invalid ESC data in SROTICM1 stream")

    coverage = {
        "gyro_samples": len(gyro),
        "rpm_snapshots": len(rpm),
        "seconds": (int(t[-1]) - int(t[0])) / 1e6,
        "max_gyro_gap_ms": float(max(gaps) / 1000),
        "gyro_records_missing": int(np.sum(seq_delta, dtype=np.uint64)) - len(seq_delta),
        "trailing_bytes": trailing,
        "usable_gyro_windows": 0,
        "single_motor_windows": [0] * 8,
    }
    observations = {(motor, order): [] for motor in range(8) for order in range(1, 6)}
    window = np.hanning(RATE)
    for start in range(int(t[0]), int(t[-1]) - WINDOW_US + 1, WINDOW_US):
        end = start + WINDOW_US
        grid = start + np.arange(RATE) * (WINDOW_US // RATE)
        first = max(0, int(np.searchsorted(t, start, side="right")) - 1)
        last = int(np.searchsorted(t, grid[-1], side="left")) + 1
        if np.any(gaps[first:last-1] > MAX_SAMPLE_GAP_US) or np.any(seq_delta[first:last-1] != 1):
            continue
        coverage["usable_gyro_windows"] += 1
        # Check snapshots bracketing the whole window. Mixed motors, a single
        # stale sample, a stop, or a Pico epoch change invalidate attribution.
        left = int(np.searchsorted(rt, start, side="right")) - 1
        right = int(np.searchsorted(rt, end, side="left"))
        if left < 0 or right >= len(rpm) or np.any(np.diff(rt[left:right+1]) > MAX_RPM_REPORT_GAP_US):
            continue
        esc = rpm[left:right+1]
        mask = int(esc["drive"][0])
        if (not mask or mask & (mask - 1) or np.any(esc["drive"] != mask) or
                np.any(esc["valid"] != mask) or np.any(esc["armed"] != 1) or
                np.any(esc["seq"] != esc["seq"][0])):
            continue
        motor = mask.bit_length() - 1
        values = esc["rpm"][:, motor]
        if np.any(values == 0):
            continue
        coverage["single_motor_windows"][motor] += 1
        axes = np.stack([np.interp(grid, t[first:last], gyro["axes"][first:last, i])
                         for i in range(3)])
        axes -= np.mean(axes, axis=1, keepdims=True)
        spectrum = np.sum(np.abs(np.fft.rfft(axes * window)) ** 2, axis=0)
        noise = max(float(np.median(spectrum[8:79])), np.finfo(float).tiny)
        for order in range(1, 6):
            expected = float(np.median(values) * order / 60)
            variation = (int(max(values)) - int(min(values))) * order / 60
            if not 8 <= expected <= 70 or variation > 2 * PEAK_TOLERANCE_HZ:
                continue
            bins = range(max(8, int(np.ceil(expected - PEAK_TOLERANCE_HZ))),
                         min(70, int(np.floor(expected + PEAK_TOLERANCE_HZ))) + 1)
            peaks = [k for k in bins if spectrum[k] > spectrum[k-1] and spectrum[k] >= spectrum[k+1]]
            peak = max(peaks, key=lambda k: spectrum[k], default=None)
            contrast = (10 * float(np.log10(max(spectrum[peak], np.finfo(float).tiny)) - np.log10(noise))
                        if peak is not None else None)
            observations[motor, order].append((expected, peak, contrast))

    candidates = []
    for (motor, order), samples in observations.items():
        matched = [(expected, peak, db) for expected, peak, db in samples if db is not None and db >= 6]
        if len(matched) < 4 or len(matched) < .75 * len(samples):
            continue
        span = max(item[0] for item in matched) - min(item[0] for item in matched)
        if span < 5:
            continue
        candidates.append({
            "motor": motor + 1,
            "harmonic": order,
            "matched_windows": len(matched),
            "eligible_windows": len(samples),
            "predicted_span_hz": round(span, 2),
            "median_peak_error_hz": round(float(np.median([abs(a-b) for a, b, _ in matched])), 2),
            "median_peak_above_background_db": round(float(np.median([db for _, _, db in matched])), 2),
        })
    candidates.sort(key=lambda row: (-row["matched_windows"], row["median_peak_error_hz"],
                                    -row["median_peak_above_background_db"]))
    return {"coverage": coverage, "candidates": candidates}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path, help="icmNNN.bin from the SROT SD card")
    args = parser.parse_args()
    try:
        report = analyze(args.log.read_bytes())
    except (OSError, ValueError) as error:
        parser.exit(2, f"{error}\n")
    print(json.dumps(report, indent=2, allow_nan=False))
    return int(not report["candidates"])


if __name__ == "__main__":
    raise SystemExit(main())
