#!/usr/bin/env python3
"""Analyze vibration or controller rate tracking from a SROT ICM log."""

import argparse
import json
from pathlib import Path

import numpy as np

HEADERS = (b"SROTICM1\x28\x00", b"SROTICM2\x28\x00",
           b"SROTICM3\x28\x00", b"SROTICM4\x28\x00")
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


def read_records(blob):
    header_size = len(HEADERS[0])
    if not blob.startswith(HEADERS):
        raise ValueError("Expected a SROTICM1–4 log with 40-byte records")
    total, trailing = divmod(len(blob) - header_size, RECORD.itemsize)
    records = np.frombuffer(blob, dtype=RECORD, offset=header_size, count=total)
    max_kind = min(HEADERS.index(blob[:header_size]) + 2, 4)
    if np.any((records["kind"] < 1) | (records["kind"] > max_kind)):
        raise ValueError("Unknown record type in SROT ICM log")
    return records, trailing


def analyze(blob):
    records, trailing = read_records(blob)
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
        raise ValueError("Invalid ESC data in SROT ICM log")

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


def analyze_tracking(blob):
    records, trailing = read_records(blob)
    control = records[records["kind"] == 3]
    stamp = control["stamp"].astype(np.int64)
    gaps = np.diff(stamp)
    seq = np.diff(control["seq"])
    if len(control) < 2:
        raise ValueError("Need at least two SROT ICM controller records")
    if (np.any(stamp <= 0) or np.any(gaps <= 0) or np.any(seq == 0) or np.any(seq > 0x7fffffff)
            or np.any(control["armed"] > 1) or np.any(control["valid"] > 7)
            or np.any(~np.isfinite(control["axes"]))):
        raise ValueError("Invalid or unordered SROT ICM controller records")

    # CONTROL records share the header slots but use them for limit bits, mode,
    # and validity of the rate-controller command and measurement.
    tracked = control[control["armed"] == 1]
    result = []
    for mode in np.unique(tracked["drive"]):
        subset = tracked[tracked["drive"] == mode]
        references = np.rad2deg(subset["axes"][:, :3].astype(float))
        measurement = np.rad2deg(subset["axes"][:, 3:].astype(float))
        report = {"mode": int(mode), "tracked_samples": len(subset), "axes": {}}
        for i, axis in enumerate(("roll", "pitch", "yaw")):
            limited = (subset["valid"] & (1 << i)) != 0
            error = np.abs(references[:, i] - measurement[:, i])
            unrestricted = error[~limited]
            report["axes"][axis] = {
                "target_rms_deg_s": round(float(np.sqrt(np.mean(references[:, i]**2))), 3),
                "tracking_rms_deg_s": round(float(np.sqrt(np.mean(error**2))), 3),
                "tracking_p95_deg_s": round(float(np.percentile(error, 95)), 3),
                "allocation_limited_samples": int(np.count_nonzero(limited)),
                "unlimited_rms_deg_s": (
                    round(float(np.sqrt(np.mean(unrestricted**2))), 3) if len(unrestricted) else None
                ),
            }
        result.append(report)
    return {
        "controller_records": len(control),
        "untracked_records": len(control) - len(tracked),
        "controller_records_missing": int(np.sum(seq, dtype=np.uint64)) - len(seq),
        "max_controller_gap_ms": float(max(gaps)/1000),
        "trailing_bytes": trailing,
        "modes": result,
    }


def analyze_filter(blob):
    records, trailing = read_records(blob)
    pairs = records[records["kind"] == 4]
    stamps = pairs["stamp"].astype(np.int64)
    gaps = np.diff(stamps)
    seq = np.diff(pairs["seq"])
    if len(pairs) < 2:
        raise ValueError("Need at least two SROTICM filter records")
    has_section_masks = blob.startswith(HEADERS[3])
    flags = pairs["valid"]
    active = flags & 0xf if has_section_masks else flags
    tracking = flags >> 4 if has_section_masks else flags
    if (np.any(stamps <= 0) or np.any(gaps <= 0) or np.any(seq == 0) or np.any(seq > 0x7fffffff)
            or (not has_section_masks and np.any(flags > 1))
            or np.any(tracking & ~active) or np.any(pairs["armed"] > 1)
            or np.any((active != 0) & (pairs["armed"] == 0))
            or np.any(~np.isfinite(pairs["axes"]))):
        raise ValueError("Invalid or unordered SROTICM filter records")
    bypass = pairs[active == 0]
    if np.any(bypass["axes"][:, :3] != bypass["axes"][:, 3:]):
        raise ValueError("Bypassed filter records must have identical input and output")

    # Evaluate the transform at the observed gyro timestamps. A missing control
    # sample is left out of both signals, avoiding interpolation across the notch.
    window_us = 2 * WINDOW_US
    minimum_samples = 380  # 95% of the nominal 400 samples per window.
    maximum_gap_us = 12_500  # One normal 5 ms slot may be missed, with timing margin.
    frequency = np.arange(1, 70.5, 0.5)
    power = np.zeros((len(frequency), 6))
    cross = np.zeros((len(frequency), 3), complex)
    used_windows = 0
    windows_by_mask = {}
    for start in range(int(stamps[0]), int(stamps[-1]) - window_us + 1, window_us):
        first = np.searchsorted(stamps, start)
        last = np.searchsorted(stamps, start + window_us)
        span = pairs[first:last]
        if (len(span) < minimum_samples
                or stamps[first] - start > maximum_gap_us
                or start + window_us - stamps[last-1] > maximum_gap_us
                or np.any(gaps[first:last-1] > maximum_gap_us)
                or np.any(seq[first:last-1] != 1)
                or not active[first]
                or np.any(active[first:last] != active[first])
                or np.any(tracking[first:last] != active[first])
                or np.any(span["drive"] != span["drive"][0])):
            continue
        time = (stamps[first:last] - start) / WINDOW_US
        # Weight by the span represented by each observation on the uneven grid.
        taper = (0.5 - 0.5 * np.cos(np.pi * time)) * np.gradient(time)
        centered = span["axes"] - np.average(span["axes"], axis=0, weights=taper)
        basis = np.exp(-2j * np.pi * frequency[:, None] * time)
        spectrum = basis @ (centered * taper[:, None] / taper.sum())
        power += np.abs(spectrum)**2
        cross += spectrum[:, 3:] * spectrum[:, :3].conj()
        used_windows += 1
        if has_section_masks:
            mask = int(active[first])
            windows_by_mask[mask] = windows_by_mask.get(mask, 0) + 1

    axes = {}
    bands = {"motion": (1, 7), "vibration": (8, 70)}
    for i, axis in enumerate(("roll", "pitch", "yaw")):
        summaries = {}
        for band, (low, high) in bands.items():
            bins = np.where((frequency >= low) & (frequency <= high))[0]
            original = float(power[bins, i].sum())
            filtered = float(power[bins, i+3].sum())
            peak = bins[np.argmax(power[bins, i])]
            peak_cross = cross[peak, i]
            peak_ratio = power[peak, i] * power[peak, i+3]
            coherence = min(1.0, float(abs(peak_cross)**2 / peak_ratio)) if peak_ratio else None
            summaries[band] = {
                "gain_db": round(float(10 * np.log10(filtered / original)), 3) if original and filtered else None,
                "peak_input_hz": float(frequency[peak]) if original else None,
                "peak_coherence": round(coherence, 3) if coherence is not None and used_windows >= 3 else None,
                "peak_phase_deg": round(float(np.angle(peak_cross, deg=True)), 3)
                    if used_windows >= 3 and coherence is not None and coherence >= 0.8 else None,
            }
        axes[axis] = summaries
    gyro_stamps = records["stamp"][records["kind"] == 1]
    overlapping = gyro_stamps[(gyro_stamps >= pairs["stamp"][0]) & (gyro_stamps <= pairs["stamp"][-1])]
    matched = len(np.intersect1d(overlapping, pairs["stamp"]))

    return {
        "filter_records": len(pairs),
        "eligible_records": len(pairs) - len(bypass),
        # Legacy captures recorded selection of the path, not actuation.
        "section_windows": windows_by_mask if has_section_masks else None,
        "acquisition_samples_in_filter_span": len(overlapping),
        "acquisition_samples_without_filter_record": len(overlapping) - matched,
        "filter_records_without_acquisition_sample": len(pairs) - matched,
        "filter_records_missing": int(np.sum(seq, dtype=np.uint64)) - len(seq),
        "max_filter_gap_ms": float(max(gaps) / 1000),
        "usable_windows": used_windows,
        "trailing_bytes": trailing,
        "axes": axes,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path, help="SROTICM1–4 capture file")
    analysis = parser.add_mutually_exclusive_group()
    analysis.add_argument("--tracking", action="store_true",
                          help="report rate tracking and allocator limiting by mode")
    analysis.add_argument("--filter-response", action="store_true",
                          help="compare paired gyro input and output around the RPM notch")
    args = parser.parse_args()
    try:
        data = args.log.read_bytes()
        if args.filter_response:
            report = analyze_filter(data)
            result = report["usable_windows"]
        elif args.tracking:
            report = analyze_tracking(data)
            result = report["modes"]
        else:
            report = analyze(data)
            result = report["candidates"]
    except (OSError, ValueError) as error:
        parser.exit(2, f"{error}\n")
    print(json.dumps(report, indent=2, allow_nan=False))
    return int(not result)


if __name__ == "__main__":
    raise SystemExit(main())
