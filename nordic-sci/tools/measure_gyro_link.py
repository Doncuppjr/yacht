#!/usr/bin/env python3
"""Measure synthetic gyro samples through YACHT, TX15 and a CRSF receiver."""
import argparse
import bisect
import json
import random
import re
import statistics
import threading
import time
from pathlib import Path

import serial

from measure_motion import PATH_PREFIX, clock_calibrations, host_timestamp, query, status


def crc8(data):
    crc = 0
    for value in data:
        crc ^= value
        for _ in range(8):
            crc = ((crc << 1) ^ (0xD5 if crc & 0x80 else 0)) & 0xFF
    return crc


def read_receiver(port, frames, failures, stop):
    buffer = bytearray()
    while not stop.is_set():
        buffer.extend(port.read(port.in_waiting or 1))
        stamp = time.monotonic_ns() / 1000
        batch = []
        while len(buffer) >= 4:
            if buffer[0] != 0xC8 or not 2 <= buffer[1] <= 62:
                del buffer[0]
                continue
            length = buffer[1] + 2
            if len(buffer) < length:
                break
            frame = buffer[:length]
            if crc8(frame[2:-1]) != frame[-1]:
                failures.append(stamp)
                del buffer[0]
                continue
            del buffer[:length]
            if frame[2] == 0x16 and length == 26:
                channels = int.from_bytes(frame[3:-1], "little")
                batch.append(((channels >> 110) & 2047, (channels >> 121) & 2047))
        frames.extend((stamp, tag, roll, len(batch)) for tag, roll in batch)


def radio_events(tx15, index=None):
    command = "btlat" if index is None else f"btlat {index}"
    _, _, _, raw = query(tx15, command, rb"BTLAT END")
    count = int(re.search(rb"BTLAT count=(\d+)", raw)[1])
    events = {
        int(seq): int(tick)
        for idx, seq, tick in re.findall(rb"(?m)^E (\d+) (\d+) (\d+)", raw)
        if index is not None and int(idx) >= index
    }
    return count, events


def distribution(values):
    if not values:
        return {}
    ordered = sorted(values)
    return {
        "min": round(ordered[0], 3), "median": round(statistics.median(ordered), 3),
        "p95": round(ordered[(95 * len(values) + 99) // 100 - 1], 3),
        "max": round(ordered[-1], 3),
    }


def capture(yacht, tx15, receiver, count):
    initial = status(yacht)
    if "interval_us=875 " not in initial or "ccc=1 " not in initial:
        raise RuntimeError(initial)
    query(yacht, "STOP", rb"YTRACE armed=0")
    frames, failures, events, injected = [], [], {}, []
    stop = threading.Event()
    reader = threading.Thread(target=read_receiver, args=(receiver, frames, failures, stop))
    reader.start()
    try:
        pre = clock_calibrations(yacht, tx15)
        index, _ = radio_events(tx15)
        rng = random.Random(875)
        for number in range(count):
            _, _, match, _ = query(yacht, "INJECT", rb"YINJECT (\d+) (\d+) (\d+) (\d+) (-?\d+)\r?\n")
            injected.append(tuple(map(int, match.groups())))
            time.sleep(rng.uniform(0.058, 0.10))
            if (number + 1) % 16 == 0 or number + 1 == count:
                index, new = radio_events(tx15, index)
                events.update(new)
        post = clock_calibrations(yacht, tx15)
        final = status(yacht)
    finally:
        stop.set()
        reader.join()

    if "interval_us=875 " not in final or "ccc=1 " not in final:
        raise RuntimeError(final)
    times = [r[0] for r in frames]
    rows = []
    for sequence, sample, notify, roll, result in injected:
        source = host_timestamp(sample, pre["yacht"], post["yacht"])
        submitted = host_timestamp(notify, pre["yacht"], post["yacht"])
        decoded = host_timestamp(events[sequence], pre["tx15"], post["tx15"]) if sequence in events else None
        expected_tag = 992 + 1.6 * (sequence - 500)
        expected_roll = 992 + 1.6 * (roll - 1500)
        start = bisect.bisect_left(times, source - 1500)
        end = bisect.bisect_right(times, source + 60000)
        tag_hits = [r for r in frames[start:end] if r[3] == 1
                    and abs(r[1] - expected_tag) <= 1.25] if result == 0 else []
        match = next((r for r in tag_hits if abs(r[2] - expected_roll) <= 1.5), None)
        rows.append({
            "sequence": sequence, "yacht_roll": roll, "notification_result": result,
            "receiver_tag": match[1] if match else None, "receiver_roll": match[2] if match else None,
            "receiver_tag_seen": bool(tag_hits),
            "sample_to_notify_ms": (submitted - source) / 1000,
            "notify_to_tx15_ms": (decoded - submitted) / 1000 if decoded is not None else None,
            "notify_to_receiver_ms": (match[0] - submitted) / 1000 if match else None,
            "sample_to_tx15_ms": (decoded - source) / 1000 if decoded is not None else None,
            "sample_to_receiver_ms": (match[0] - source) / 1000 if match else None,
            "tx15_to_receiver_ms": (match[0] - decoded) / 1000 if match and decoded is not None else None,
        })
    summary = {field: distribution([r[field] for r in rows if r[field] is not None])
               for field in ("sample_to_notify_ms", "notify_to_tx15_ms", "notify_to_receiver_ms",
                             "sample_to_tx15_ms", "sample_to_receiver_ms", "tx15_to_receiver_ms")}
    return {
        "status_start": initial, "status_end": final, "injected": len(rows),
        "notifications_accepted": sum(r["notification_result"] == 0 for r in rows),
        "matched_at_tx15": sum(r["sample_to_tx15_ms"] is not None for r in rows),
        "receiver_tags_seen": sum(r["receiver_tag_seen"] for r in rows),
        "matched_at_receiver": sum(r["sample_to_receiver_ms"] is not None for r in rows),
        "receiver_frames": len(frames), "crc_errors": len(failures),
        "receiver_frame_rate": round((len(times)-1)*1e6/(times[-1]-times[0]), 2) if len(times)>1 else None,
        "clock_alignment_half_width_ms": max(c["yacht"]["width"]+c["tx15"]["width"] for c in (pre, post))/2000,
        "summary": summary, "rows": rows, "clock_calibration": {"pre": pre, "post": post},
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("result", type=Path)
    parser.add_argument("--count", type=int, choices=range(1, 201), metavar="1..200", default=100)
    parser.add_argument("--yacht", default=PATH_PREFIX + "2.4:1.0")
    parser.add_argument("--tx15", default=PATH_PREFIX + "2.3:1.0")
    parser.add_argument("--receiver", default="/dev/ttyAMA0")
    args = parser.parse_args()
    with serial.Serial(args.yacht, 115200, timeout=0, write_timeout=.8, exclusive=True) as yacht, \
         serial.Serial(args.tx15, 115200, timeout=0, write_timeout=.8, exclusive=True) as tx15, \
         serial.Serial(args.receiver, 420000, timeout=.04, exclusive=True) as receiver:
        time.sleep(.15)
        result = capture(yacht, tx15, receiver, args.count)
    args.result.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps({k:v for k,v in result.items() if k not in ("rows", "clock_calibration")}, indent=2))


if __name__ == "__main__":
    main()
