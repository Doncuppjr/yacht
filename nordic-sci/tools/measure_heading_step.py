#!/usr/bin/env python3
"""Measure hardware recovery from a USB-only, 45-degree shadow yaw step."""

import argparse
import csv
import json
import statistics
import time
from pathlib import Path

from serial import Serial

from measure_heading import query, signed_delta


FIELDS = ("active", "sample_ms", "samples", "residual_cd", "live_residual_cd", "slew_cdps")


def capture(port, path):
    rows = []
    with Serial(port, 115200, timeout=0.1, exclusive=True) as usb, path.open(
        "w", newline=""
    ) as file:
        writer = csv.DictWriter(file, fieldnames=FIELDS)
        writer.writeheader()
        baseline = []
        for _ in range(10):
            row = query(usb, "MAGDIAG", "YMAGDIAG")
            if row["valid"] and row["slow"] and row["enabled"]:
                baseline.append(abs(row["residual_cd"]))
            time.sleep(0.12)
        if len(baseline) < 8 or statistics.median(baseline) > 300:
            raise RuntimeError("Compass and live yaw must agree within 3 degrees before the step")
        initial = query(usb, "MAGSTEP", "YMAGSTEP")
        if not initial["started"]:
            raise RuntimeError("No fresh compass correction, or a test is already running")
        print(f"Started shadow yaw offset of {initial['offset_cd'] / 100:.2f} degrees",
              flush=True)
        try:
            start = time.monotonic()
            previous = 0
            while time.monotonic() - start < 65:
                tick = time.monotonic()
                row = query(usb, "MAGSTEP?", "YMAGSTEPSAMPLE")
                if row["samples"] != previous:
                    previous = row["samples"]
                    rows.append(row)
                    writer.writerow(row)
                    file.flush()
                time.sleep(max(0, 0.03 - (time.monotonic() - tick)))
        finally:
            query(usb, "MAGSTEPSTOP", "YMAGSTEP")
    return rows


def summarize(rows):
    if len(rows) < 20 or rows[-1]["sample_ms"] < 60000:
        raise RuntimeError("Insufficient valid compass data for the 60-second test")

    # Report crossings of a centered 11-point median to suppress compass noise.
    # Difference from the live estimator also cancels the common field noise.
    def relative(row):
        return signed_delta(row["residual_cd"], row["live_residual_cd"])

    smooth = [(rows[i]["sample_ms"], statistics.median(abs(relative(row))
               for row in rows[i-5:i+6])) for i in range(5, len(rows)-5)]
    crossings = {f"to_{degrees:g}_deg_s": next(
        (ms / 1000 for ms, value in smooth if value <= degrees * 100), None
    ) for degrees in (22.5, 16, 5, 2, 1)}
    final = [row for row in rows if 59500 <= row["sample_ms"] <= 60500]
    return {
        "captured_samples": len(rows),
        "valid_compass_updates": rows[-1]["samples"],
        "first_sample_ms": rows[0]["sample_ms"],
        "first_measured_offset_deg": abs(relative(rows[0])) / 100,
        "first_shadow_error_vs_compass_deg": abs(rows[0]["residual_cd"]) / 100,
        "peak_slew_deg_s": max(abs(row["slew_cdps"]) for row in rows) / 100,
        "shadow_relative_to_live_at_60_s_deg": (
            statistics.median(abs(relative(row)) for row in final) / 100 if final else None
        ),
        "shadow_median_absolute_error_vs_compass_at_60_s_deg": (
            statistics.median(abs(row["residual_cd"]) for row in final) / 100 if final else None
        ),
        **crossings,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    parser.add_argument("--port", required=True)
    args = parser.parse_args()
    print(json.dumps(summarize(capture(args.port, args.csv)), indent=2))


if __name__ == "__main__":
    main()
