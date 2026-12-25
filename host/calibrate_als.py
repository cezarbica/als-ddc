#!/usr/bin/env python3
"""Interactive 4-point calibration helper for ALS-PT19 on Digispark DigiUSB."""

from __future__ import annotations

import json
import statistics
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from als_ddc_daemon import DigiUSBReader  # noqa: E402

STEPS = [
    ("dark_black_monitor", "Turn ALL lights OFF and show a black screen on the monitor"),
    ("low_lights", "Turn LOW room lights ON (normal dim evening lighting)"),
    ("high_lights", "Turn HIGH room lights ON (bright room lighting)"),
    ("phone_flashlight", "Shine your PHONE FLASHLIGHT directly at the sensor"),
]


def sample_point(reader: DigiUSBReader, duration_s: float = 4.0) -> dict:
    values: list[float] = []
    last_seq = None
    deadline = time.monotonic() + duration_s

    while time.monotonic() < deadline:
        for frame in reader.drain_available_frames():
            if frame.seq is not None and frame.seq == last_seq:
                continue
            last_seq = frame.seq
            values.append(frame.value)
            print(f"\r  reading: {frame.value:6.1f} (samples: {len(values)})", end="", flush=True)
        time.sleep(0.05)

    print()
    if not values:
        raise RuntimeError("No fresh readings received from Digispark.")

    return {
        "samples": len(values),
        "min": min(values),
        "median": round(statistics.median(values), 2),
        "mean": round(statistics.mean(values), 2),
        "max": max(values),
    }


def main() -> int:
    reader = DigiUSBReader(usb_timeout_ms=250)
    print("Connecting to Digispark DigiUSB (16c0:05df)...")
    if not reader.connect():
        print("ERROR: Digispark not found. Make sure als-ddc.service is stopped first.", file=sys.stderr)
        return 1

    results: dict[str, dict] = {}
    try:
        for key, prompt in STEPS:
            input(f"\n[{key}] {prompt}.\nPress Enter to measure for 4s... ")
            # Drain any stale buffered bytes from the previous lighting state
            reader.read_available_frames()
            time.sleep(0.3)
            stats = sample_point(reader, duration_s=4.0)
            results[key] = stats
            print(
                f"  -> min={stats['min']}  median={stats['median']}  "
                f"mean={stats['mean']}  max={stats['max']}  (n={stats['samples']})"
            )
    finally:
        reader.close()

    out_path = Path(__file__).resolve().parent / "calibration.json"
    out_path.write_text(json.dumps(results, indent=2) + "\n", encoding="utf-8")

    print("\n=== Calibration Summary ===")
    for key, _ in STEPS:
        s = results[key]
        print(f"{key:20s}: median={s['median']:6.1f}  mean={s['mean']:6.1f}  range={s['min']}..{s['max']}")
    print(f"\nSaved to {out_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
