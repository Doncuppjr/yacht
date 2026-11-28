#!/usr/bin/env python3
"""Match YACHT IMU motion events to the TX15 Bluetooth trainer decoder."""
import argparse
import json
import re
import time
from pathlib import Path

import serial

PATH_PREFIX = "/dev/serial/by-path/platform-xhci-hcd.1-usb-0:"
WRAP = 2**32


def host_us():
    return time.monotonic_ns() / 1000


def query(device, command, pattern):
    device.reset_input_buffer()
    start = host_us()
    device.write(command.encode() + b"\r\n")
    received = b""
    deadline = time.monotonic() + 3
    while time.monotonic() < deadline:
        received += device.read(device.in_waiting or 1)
        match = re.search(pattern, received)
        if match:
            return start, host_us(), match, received
        time.sleep(0.00015)
    raise RuntimeError(f"{command}: {received!r}")


def calibration(device, command, pattern):
    measurements = []
    for index in range(35):
        # Vary the request phase against both devices' USB service cadence.
        time.sleep((index * 7 % 19) / 1000)
        start, end, match, _ = query(device, command, pattern)
        measurements.append((start, end, int(match[1])))

    start, end, reference = min(measurements, key=lambda row: row[1] - row[0])
    lower, upper = start, end
    for first, last, tick in measurements:
        delta = clock_delta(reference, tick)
        allowance = abs(delta) * 0.0005 + 32  # LF clock tolerance and tick rounding
        lower = max(lower, first - delta - allowance)
        upper = min(upper, last - delta + allowance)
    if lower > upper:
        lower, upper = start, end
    return {"host": (lower + upper) / 2, "tick": reference,
            "width": upper - lower, "best_rtt": end - start}



def clock_calibrations(yacht, tx15):
    return {
        "yacht": calibration(yacht, "T", rb"YTIME (\d+)\r?\n"),
        "tx15": calibration(tx15, "bttime", rb"BTCLOCK (\d+)\r?\n"),
    }


def clock_delta(before, after):
    return (after - before + WRAP // 2) % WRAP - WRAP // 2


def host_timestamp(tick, pre, post):
    elapsed = clock_delta(pre["tick"], tick)
    scale = (post["host"] - pre["host"]) / clock_delta(pre["tick"], post["tick"])
    return pre["host"] + elapsed * scale


def status(yacht):
    return query(yacht, "STATUS", rb"YACHT interval_us=(\d+)[^\n]*\n")[2][0].decode().strip()


def watch_trace(device, command, end):
    return query(device, command, end)[3]


def capture_start(yacht, tx15, path, first_count=False):
    settings = status(yacht)
    if "ccc=1" not in settings:
        raise RuntimeError(settings)
    pre = clock_calibrations(yacht, tx15)
    _, _, count, _ = query(tx15, "btlat", rb"BTLAT count=(\d+)[\s\S]*?BTLAT END")
    yevents = watch_trace(yacht, "TRACE", rb"YTRACE END")
    seen = re.findall(rb"(?m)^Y (\d+) ", yevents)
    query(yacht, "ARM1" if first_count else "ARM", rb"YTRACE armed=1")
    data = {
        "status_start": settings,
        "yacht_previous": int(seen[-1]) if seen else 0,
        "tx15_first_index": int(count[1]),
        "pre": pre,
    }
    path.write_text(json.dumps(data, indent=2) + "\n")
    print(settings)


def stats(values):
    values = sorted(values)
    return {
        key: round(values[round((len(values) - 1) * factor)], 3)
        for key, factor in [("min", 0), ("median", 0.5), ("p95", 0.95), ("max", 1)]
    } if values else {}


def capture_finish(yacht, tx15, path):
    data = json.loads(path.read_text())
    query(yacht, "STOP", rb"YTRACE armed=0")
    post = clock_calibrations(yacht, tx15)
    yevents = watch_trace(yacht, "TRACE", rb"YTRACE END")
    tevents = watch_trace(tx15, "btlat", rb"BTLAT END")
    found = {
        int(match[2]): int(match[3])
        for match in re.finditer(rb"(?m)^E (\d+) (\d+) (\d+)", tevents)
        if int(match[1]) >= data["tx15_first_index"]
    }
    previous = data["yacht_previous"]
    rows = []
    yacht_events = []
    for match in re.finditer(rb"(?m)^Y (\d+) (\d+) (\d+) (\d+) (\d+) (\d+)", yevents):
        sequence, onset, sample, roll, pitch, yaw = map(int, match.groups())
        if (sequence - previous) % 255 not in range(1, 33):
            continue
        yacht_events.append([sequence, onset, sample, roll, pitch, yaw])
        if sequence in found:
            received = host_timestamp(found[sequence], data["pre"]["tx15"], post["tx15"])
            detection = host_timestamp(onset, data["pre"]["yacht"], post["yacht"])
            fused_sample = host_timestamp(sample, data["pre"]["yacht"], post["yacht"])
            rows.append({
                "sequence": sequence,
                "channels": [roll, pitch, yaw],
                "detection_to_decode_ms": (received - detection) / 1000,
                "sample_to_decode_ms": (received - fused_sample) / 1000,
                "detection_to_sample_ms": (fused_sample - detection) / 1000,
            })
    data.update({
        "status_end": status(yacht),
        "post": post,
        "rows": rows,
        "yacht_events": yacht_events,
        "tx15_events": found,
        "summary": {
            "tagged": len(yacht_events),
            "matched": len(rows),
            "clock_alignment_half_width_ms": round(max(
                (a["yacht"]["width"] + a["tx15"]["width"]) / 2000 for a in (data["pre"], post)
            ), 3),
            **{name: stats([row[name] for row in rows]) for name in (
                "detection_to_decode_ms", "sample_to_decode_ms", "detection_to_sample_ms"
            )},
        },
    })
    path.write_text(json.dumps(data, indent=2) + "\n")
    print(json.dumps(data["summary"], indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=["start", "finish"])
    parser.add_argument("result", type=Path)
    parser.add_argument("--first-count", action="store_true", help="Tag the first one-count change")
    parser.add_argument("--yacht", default=PATH_PREFIX + "2.4:1.0")
    parser.add_argument("--tx15", default=PATH_PREFIX + "2.3:1.0")
    args = parser.parse_args()
    with serial.Serial(args.yacht, 115200, timeout=0, write_timeout=0.8, exclusive=True) as yacht, \
         serial.Serial(args.tx15, 115200, timeout=0, write_timeout=0.8, exclusive=True) as tx15:
        time.sleep(0.15)
        if args.stage == "start":
            capture_start(yacht, tx15, args.result, args.first_count)
        else:
            capture_finish(yacht, tx15, args.result)


if __name__ == "__main__":
    main()
