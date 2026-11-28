#!/usr/bin/env python3
"""Measure sensor corrections during a two-minute YACHT motion sequence."""

import argparse
import csv
import json
import math
import statistics
import time
from pathlib import Path

from serial import Serial

from measure_heading import percentile, query, signed_delta


PHASES = (
    (0, 10, "still_start"),
    (10, 35, "yaw"),
    (35, 60, "pitch"),
    (60, 80, "roll"),
    (80, 105, "mixed"),
    (105, 120, "still_end"),
)
MOUNT_PHASES = (
    (0, 8, "forward"),
    (8, 23, "nod_up"),
    (23, 28, "forward_mid"),
    (28, 44, "roll_right"),
    (44, 53, "forward_return"),
)
MAG_COUNTS = ("mag_used", "mag_fast", "mag_stale", "mag_field",
              "mag_accel", "mag_dip", "mag_held", "mag_other")


def capture(device, output, phases):
    rows = []
    with Serial(device, 115200, timeout=.1, exclusive=True) as usb, output.open(
        "w", newline=""
    ) as file:
        initial = query(usb, "HTTRACE", "YHT")
        writer = csv.DictWriter(file, fieldnames=("seconds", "phase", *initial.keys()))
        writer.writeheader()
        start = time.monotonic()
        phase = 0
        duration = phases[-1][1]
        try:
            while (tick := time.monotonic()) - start < duration:
                row = query(usb, "HTTRACE", "YHT")
                elapsed = (row["ms"] - initial["ms"]) % 2**32 / 1000
                if elapsed >= duration:
                    break
                while elapsed >= phases[phase][1]:
                    phase += 1
                row.update(seconds=elapsed, phase=phases[phase][2])
                rows.append(row)
                writer.writerow(row)
                file.flush()
                time.sleep(max(0, .04 - (time.monotonic() - tick)))
        finally:
            query(usb, "HTSTOP", "YHT")
    return rows


def summarize(rows):
    summary = {}
    for _, _, phase in PHASES:
        window = [row for row in rows if row["phase"] == phase]
        if not window:
            continue
        counts = {key: sum(row.get(key, 0) for row in window) for key in MAG_COUNTS}
        compass_samples = sum(counts.values())
        used = [row for row in window if row["mag_used"] and row["heading_valid"]]
        summary[phase] = {
            "imu_samples": sum(row["imu"] for row in window),
            "gyro_peak_deg_s_p95": round(percentile([r["peak"] for r in window], .95) / 100, 2),
            "gravity_disagreement_deg_p95": round(
                2 * math.degrees(math.asin(min(percentile([r["gravity"] for r in window], .95)
                                               / 2000, 1))), 2),
            "accel_roll_total_deg": round(sum(r["ar"] for r in window) / 1e6, 2),
            "accel_pitch_total_deg": round(sum(r["ap"] for r in window) / 1e6, 2),
            "compass_applied_pct": round(100 * counts["mag_used"] / compass_samples, 1)
            if compass_samples else None,
            "compass_decisions": counts,
            "compass_applied_slew_p95_deg_s": round(percentile([abs(r["slew"]) for r in used], .95) / 100, 2)
            if used else None,
            "compass_applied_residual_p95_deg": round(percentile([abs(r["residual"]) for r in used], .95) / 100, 2)
            if used else None,
        }
    baseline = [row for row in rows if 4 <= row["seconds"] < 9]
    final = [row for row in rows if 114 <= row["seconds"] < 119]
    if baseline and final:
        summary["fixed_mark_final_minus_initial_deg"] = {
            axis: round(signed_delta(
                statistics.median(row[axis] for row in final),
                statistics.median(row[axis] for row in baseline)
            ) / 100, 2)
            for axis in ("roll", "pitch", "yaw")
        }
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    parser.add_argument("--port", required=True)
    parser.add_argument("--head-mount", action="store_true",
                        help="capture the shorter forward, nod-up, and right-roll calibration")
    args = parser.parse_args()
    if args.head_mount:
        rows = capture(args.port, args.csv, MOUNT_PHASES)
        print(f"Captured {len(rows)} rows for head-mount calibration")
    else:
        print(json.dumps(summarize(capture(args.port, args.csv, PHASES)), indent=2))


if __name__ == "__main__":
    main()
