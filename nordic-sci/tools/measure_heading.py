#!/usr/bin/env python3
"""Record YACHT's magnetometer and IMU yaw estimates over USB."""

import argparse
import csv
import json
import statistics
import time
from pathlib import Path

from serial import Serial


FIELDS = (
    "elapsed_s", "enabled", "valid", "slow", "seq", "mag_ms", "imu_ms", "age_ms",
    "sample_skew_ms", "mag_cd", "imu_cd", "fused_cd", "residual_cd",
    "imu_error_cd", "correction_cd", "slew_cdps",
)


def query(port, command, prefix):
    deadline = time.monotonic() + 2
    while time.monotonic() < deadline:
        port.write((command + "\n").encode())
        while line := port.readline().decode(errors="replace").strip():
            if line.startswith(prefix + " "):
                return {key: int(value) for key, value in
                        (item.split("=", 1) for item in line.split()[1:])}
    raise RuntimeError(f"YACHT did not reply to {command}")


def capture(port, path, seconds, recover_after):
    rows = []
    with Serial(port, 115200, timeout=0.12, exclusive=True) as usb, path.open(
        "w", newline=""
    ) as file:
        writer = csv.DictWriter(file, fieldnames=FIELDS)
        writer.writeheader()
        initial = query(usb, "MAGSTAT", "YMAGSTAT")
        if not initial["calibrated"]:
            raise RuntimeError("YACHT must have a magnetometer calibration")
        try:
            if recover_after is not None:
                query(usb, "MAGOFF", "YMAGSTAT")
            start = time.monotonic()
            recovered = False
            sequence = None
            while (elapsed := time.monotonic() - start) < seconds:
                tick = time.monotonic()
                if recover_after is not None and elapsed >= recover_after and not recovered:
                    query(usb, "MAGON", "YMAGSTAT")
                    recovered = True
                row = query(usb, "MAGDIAG", "YMAGDIAG")
                if row["seq"] != sequence:
                    sequence = row["seq"]
                    row["elapsed_s"] = round(elapsed, 3)
                    row["sample_skew_ms"] = (
                        (row["imu_ms"] - row["mag_ms"] + 2**31) % 2**32 - 2**31
                    )
                    rows.append(row)
                    writer.writerow(row)
                    file.flush()
                time.sleep(max(0, 0.08 - (time.monotonic() - tick)))
        finally:
            if recover_after is not None:
                query(usb, "MAGON" if initial["enabled"] else "MAGOFF", "YMAGSTAT")
    return rows


def percentile(values, fraction):
    values = sorted(values)
    return values[round(fraction * (len(values) - 1))]


def signed_delta(end, start):
    return (end - start + 18000) % 36000 - 18000


def summarize(rows):
    rows = [row for row in rows if row["valid"]]
    if not rows:
        return {}
    result = {
        "valid_samples": len(rows),
        "imu_state_minus_mag_read_ms_p05_p50_p95": [
            percentile([row["sample_skew_ms"] for row in rows], q) for q in (0.05, .5, .95)
        ],
    }
    for enabled in (0, 1):
        phase = [row for row in rows if row["enabled"] == enabled and row["slow"]]
        if len(phase) < 10:
            continue
        start, end = phase[0]["elapsed_s"], phase[-1]["elapsed_s"]
        first = [row for row in phase if row["elapsed_s"] <= start + 5]
        last = [row for row in phase if row["elapsed_s"] >= end - 5]
        before, after = (
            statistics.median(row["imu_error_cd"] for row in window)
            for window in (first, last)
        )
        result["assist_on" if enabled else "assist_off"] = {
            "seconds": round(end - start, 1),
            "imu_error_change_deg": round(signed_delta(after, before) / 100, 2),
            "starting_residual_deg": round(statistics.median(row["residual_cd"] for row in first) / 100, 2),
            "ending_residual_deg": round(statistics.median(row["residual_cd"] for row in last) / 100, 2),
            "peak_correction_slew_deg_s": max(abs(row["slew_cdps"]) for row in phase) / 100,
            "net_correction_deg": (phase[-1]["correction_cd"] - phase[0]["correction_cd"]) / 100,
        }
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    parser.add_argument("--port", required=True)
    parser.add_argument("--seconds", type=float, default=60)
    parser.add_argument("--recover-after", type=float,
                        help="start with correction off and turn it on at this elapsed second")
    args = parser.parse_args()
    if args.seconds <= 0:
        parser.error("--seconds must be positive")
    if args.recover_after is not None and not 0 < args.recover_after < args.seconds:
        parser.error("--recover-after must fall inside the capture")
    print(json.dumps(summarize(capture(args.port, args.csv, args.seconds, args.recover_after)), indent=2))


if __name__ == "__main__":
    main()
