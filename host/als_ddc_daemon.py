#!/usr/bin/env python3
"""Read ambient light levels from a Digispark (DigiUSB) and adjust monitors via ddcutil.

Includes:
  - Non-blocking background USB reader queue (zero dropped frames while DDC runs)
  - Non-blocking background DDC writer thread with rate-limit cooldown & coalescing
  - Anti-oscillation pipeline: rolling median pre-filter + 30s time-weighted moving
    average + persistence debounce confirmation before triggering DDC writes
  - Protection against USB disconnect, stale data, and slow data
"""

from __future__ import annotations

import argparse
import collections
import json
import math
import os
import re
import statistics
import subprocess
import sys
import threading
import time
from dataclasses import dataclass
from typing import Optional

try:
    import usb.core
    import usb.util
except ImportError as exc:
    sys.exit(
        "Missing dependency: pyusb\n"
        "Install it with: sudo apt install python3-usb  (or: pip install pyusb)\n"
        f"Details: {exc}"
    )

# Standard DigiUSB (V-USB) identifiers
DIGIUSB_VID = 0x16C0
DIGIUSB_PID = 0x05DF

# HID Feature Report GET_REPORT request used by DigiUSB
USB_HID_REPORT_TYPE_FEATURE = 0x03
USBRQ_HID_GET_REPORT = 0x01
REQ_TYPE_IN = usb.util.build_request_type(
    usb.util.CTRL_IN,
    usb.util.CTRL_TYPE_CLASS,
    usb.util.CTRL_RECIPIENT_DEVICE,
)


@dataclass(frozen=True)
class SensorFrame:
    value: float
    seq: Optional[int]
    received_at: float


class DigiUSBReader:
    """Line-buffered reader for Digispark DigiUSB devices."""

    def __init__(
        self,
        vid: int = DIGIUSB_VID,
        pid: int = DIGIUSB_PID,
        usb_timeout_ms: int = 500,
    ) -> None:
        self.vid = vid
        self.pid = pid
        self.usb_timeout_ms = usb_timeout_ms
        self.dev: Optional[usb.core.Device] = None
        self._buf = bytearray()

    @property
    def is_connected(self) -> bool:
        return self.dev is not None

    def connect(self) -> bool:
        self.close()
        dev = usb.core.find(idVendor=self.vid, idProduct=self.pid)
        if dev is None:
            return False

        # Detach Linux usbhid driver if it claimed interface 0
        try:
            if dev.is_kernel_driver_active(0):
                dev.detach_kernel_driver(0)
        except (NotImplementedError, usb.core.USBError):
            pass

        self.dev = dev
        self._buf.clear()
        return True

    def close(self) -> None:
        self._buf.clear()
        if self.dev is not None:
            try:
                usb.util.dispose_resources(self.dev)
            except Exception:
                pass
            self.dev = None

    def read_byte(self) -> Optional[int]:
        if self.dev is None:
            return None
        data = self.dev.ctrl_transfer(
            REQ_TYPE_IN,
            USBRQ_HID_GET_REPORT,
            (USB_HID_REPORT_TYPE_FEATURE << 8) | 0,
            0,
            1,
            timeout=self.usb_timeout_ms,
        )
        if data:
            return int(data[0])
        return None

    @staticmethod
    def _parse_value(val_s: str) -> Optional[float]:
        if not val_s:
            return None
        try:
            val = float(val_s)
        except ValueError:
            return None
        if math.isfinite(val) and 0.0 <= val <= 1023.0:
            return val
        return None

    @staticmethod
    def _parse_raw_line(raw: bytes) -> Optional[SensorFrame]:
        """Parse 'seq,value' (int or float value; ASCII or 1-byte raw seq) or legacy 'value'."""
        now = time.monotonic()
        if b"," in raw:
            seq_b, val_b = raw.split(b",", 1)
            val = DigiUSBReader._parse_value(val_b.decode("ascii", errors="ignore").strip())
            if val is None:
                return None

            seq_stripped = seq_b.strip()
            if len(seq_b) > 1 and seq_stripped.isdigit() and seq_stripped.isascii():
                seq = int(seq_stripped)
                if 0 <= seq <= 255:
                    return SensorFrame(value=val, seq=seq, received_at=now)
                return None
            if len(seq_b) == 1:
                # 1-byte seq: could be ASCII '0'..'9' (from decimal 0..9) OR raw uint8_t byte (0x00..0xFF).
                # Note: new firmware sends '0.0' with '.' in val_b, whereas old firmware sends integer val_b.
                has_decimal = b"." in val_b
                if has_decimal and seq_b.isdigit():
                    return SensorFrame(value=val, seq=int(seq_b), received_at=now)
                return SensorFrame(value=val, seq=seq_b[0], received_at=now)
            return None

        val = DigiUSBReader._parse_value(raw.decode("ascii", errors="ignore").strip())
        if val is not None:
            return SensorFrame(value=val, seq=None, received_at=now)
        return None

    def _consume_byte(self, b: int) -> Optional[SensorFrame]:
        if b in (ord("\r"), ord("\n")):
            if self._buf:
                raw_bytes = bytes(self._buf)
                self._buf.clear()
                return self._parse_raw_line(raw_bytes)
            return None

        # Guard against unbounded garbage if a byte gets dropped
        if len(self._buf) < 24:
            self._buf.append(b)
        else:
            self._buf.clear()
        return None

    def drain_available_frames(self, max_bytes: int = 256) -> list[SensorFrame]:
        """Drain currently buffered bytes without sleeping and return all complete frames."""
        if self.dev is None:
            return []

        frames: list[SensorFrame] = []
        for _ in range(max_bytes):
            b = self.read_byte()
            if b is None or b == 0:
                break
            frame = self._consume_byte(b)
            if frame is not None:
                frames.append(frame)
        return frames

    def read_available_frames(self, max_bytes: int = 128) -> Optional[SensorFrame]:
        """Drain currently buffered bytes and return the newest frame (compat helper)."""
        frames = self.drain_available_frames(max_bytes=max_bytes)
        return frames[-1] if frames else None


class AsyncDigiUSBReader:
    """Non-blocking wrapper that reads DigiUSB in a daemon thread.

    Buffers all incoming frames in a bounded queue so no samples are lost while
    the main loop or DDC bus is busy.
    """

    def __init__(
        self,
        vid: int = DIGIUSB_VID,
        pid: int = DIGIUSB_PID,
        usb_timeout_ms: int = 250,
        poll_sleep_s: float = 0.10,
        post_frame_sleep_s: float = 0.35,
        max_queue: int = 256,
    ) -> None:
        self._reader = DigiUSBReader(vid=vid, pid=pid, usb_timeout_ms=usb_timeout_ms)
        self._poll_sleep_s = max(0.01, poll_sleep_s)
        self._post_frame_sleep_s = max(0.0, post_frame_sleep_s)
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._reconnect = threading.Event()
        self._activity = threading.Event()
        self._thread: Optional[threading.Thread] = None

        self._frames: collections.deque[SensorFrame] = collections.deque(maxlen=max_queue)
        self._pending_error: Optional[str] = None
        self._connected = False

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="digiusb-reader", daemon=True)
        self._thread.start()

    def stop(self, timeout_s: float = 2.0) -> None:
        self._stop.set()
        self._activity.set()
        if self._thread is not None:
            self._thread.join(timeout=timeout_s)
            self._thread = None
        self._reader.close()
        with self._lock:
            self._connected = False
            self._frames.clear()

    def request_reconnect(self) -> None:
        """Ask the reader thread to close and reopen the USB handle safely."""
        self._reconnect.set()

    def wait_for_activity(self, timeout_s: float = 1.0) -> bool:
        """Block until unread frames or state changes exist, or timeout expires."""
        return self._activity.wait(timeout=timeout_s)

    def wake(self) -> None:
        """Wake the main loop immediately from another thread (e.g. bright-window spike)."""
        self._activity.set()

    def poll_frames(self) -> tuple[bool, list[SensorFrame], Optional[str]]:
        """Non-blocking snapshot: (is_connected, all_frames_since_last_poll, error_or_none)."""
        with self._lock:
            connected = self._connected
            frames = list(self._frames)
            err = self._pending_error
            self._frames.clear()
            self._pending_error = None
            self._activity.clear()
        return connected, frames, err

    def poll(self) -> tuple[bool, Optional[SensorFrame], Optional[str]]:
        """Compat helper returning only the newest frame."""
        connected, frames, err = self.poll_frames()
        return connected, (frames[-1] if frames else None), err

    def _run(self) -> None:
        reconnect_delay = 1.0
        next_connect_at = 0.0

        while not self._stop.is_set():
            if self._reconnect.is_set():
                self._reconnect.clear()
                self._reader.close()
                with self._lock:
                    self._connected = False
                    self._frames.clear()
                next_connect_at = time.monotonic() + 1.0

            if not self._reader.is_connected:
                now = time.monotonic()
                if now < next_connect_at:
                    self._stop.wait(timeout=min(0.25, next_connect_at - now))
                    continue
                try:
                    ok = self._reader.connect()
                except usb.core.NoBackendError as exc:
                    with self._lock:
                        self._connected = False
                        self._pending_error = f"FATAL_NO_BACKEND: {exc}"
                    self._activity.set()
                    return
                except (usb.core.USBError, OSError) as exc:
                    ok = False
                    with self._lock:
                        self._connected = False
                        self._pending_error = str(exc)
                    self._activity.set()

                if not ok:
                    next_connect_at = now + reconnect_delay
                    reconnect_delay = min(10.0, reconnect_delay * 2.0)
                    continue

                reconnect_delay = 1.0
                with self._lock:
                    self._connected = True
                    self._frames.clear()
                self._activity.set()

            try:
                new_frames = self._reader.drain_available_frames()
            except (usb.core.USBError, OSError) as exc:
                self._reader.close()
                with self._lock:
                    self._connected = False
                    self._frames.clear()
                    self._pending_error = f"USB error: {exc}"
                self._activity.set()
                next_connect_at = time.monotonic() + reconnect_delay
                reconnect_delay = min(10.0, reconnect_delay * 2.0)
                continue

            if new_frames:
                with self._lock:
                    self._frames.extend(new_frames)
                self._activity.set()
                # Buffer is now drained; sleep most of the 500 ms firmware period before polling again
                if self._post_frame_sleep_s > 0:
                    self._stop.wait(timeout=self._post_frame_sleep_s)
            else:
                self._stop.wait(timeout=self._poll_sleep_s)


class ProtectionMonitor:
    """Tracks USB health, stale data, and slow data arrival."""

    def __init__(
        self,
        stale_timeout: float,
        slow_threshold: float,
        recovery_samples: int,
    ) -> None:
        self.stale_timeout = stale_timeout
        self.slow_threshold = slow_threshold
        self.recovery_samples = max(1, recovery_samples)

        self.state = "DISCONNECTED"
        self.last_seq: Optional[int] = None
        self.last_fresh_at: Optional[float] = None
        self.consecutive_good = 0
        self.fallback_applied = False
        self._last_warn_at = 0.0

    def _warn_throttled(self, msg: str, every_s: float = 10.0) -> None:
        now = time.monotonic()
        if now - self._last_warn_at >= every_s:
            print(msg, file=sys.stderr, flush=True)
            self._last_warn_at = now

    def mark_disconnected(self, reason: str) -> None:
        if self.state != "DISCONNECTED":
            print(f"[protect] DISCONNECTED: {reason}", file=sys.stderr, flush=True)
            self.fallback_applied = False
        self.state = "DISCONNECTED"
        self.last_seq = None
        self.last_fresh_at = None
        self.consecutive_good = 0

    def mark_connected(self) -> None:
        self.state = "WAIT_DATA"
        self.last_seq = None
        self.last_fresh_at = None
        self.consecutive_good = 0
        self.fallback_applied = False
        print("[info] Digispark DigiUSB connected; waiting for fresh data...", flush=True)

    def check_stale(self, now: float) -> bool:
        """Return True if data has gone stale past stale_timeout."""
        if self.last_fresh_at is None:
            return False
        age = now - self.last_fresh_at
        if age > self.stale_timeout:
            if self.state != "STALE":
                print(
                    f"[protect] STALE: no fresh frame for {age:.1f}s (limit {self.stale_timeout:.1f}s); holding brightness.",
                    file=sys.stderr,
                    flush=True,
                )
                self.fallback_applied = False
            self.state = "STALE"
            self.consecutive_good = 0
            return True
        return False

    def needs_force_reconnect(self, now: float) -> bool:
        if self.last_fresh_at is None:
            return False
        return (now - self.last_fresh_at) > (self.stale_timeout * 2.0)

    def evaluate_frame(self, frame: SensorFrame) -> tuple[bool, str]:
        """Validate freshness and arrival speed.

        Returns (should_use_frame, status_reason).
        """
        # 1. Duplicate sequence number check (stale/replayed frame)
        if frame.seq is not None and self.last_seq is not None and frame.seq == self.last_seq:
            self._warn_throttled(f"[protect] STALE frame ignored (duplicate seq={frame.seq}).")
            return False, "duplicate_seq"

        now = frame.received_at
        prev_fresh = self.last_fresh_at
        self.last_seq = frame.seq
        self.last_fresh_at = now

        # 2. First frame after connect/reconnect
        if prev_fresh is None:
            self.consecutive_good = 1
            if self.recovery_samples <= 1:
                self.state = "OK"
                self.fallback_applied = False
                return True, "ok"
            self.state = "RECOVERING"
            return False, f"recovering ({self.consecutive_good}/{self.recovery_samples})"

        # 3. Slow data check (inter-arrival latency too high)
        dt = now - prev_fresh
        if dt > self.slow_threshold:
            self.consecutive_good = 0
            if self.state != "SLOW":
                print(
                    f"[protect] SLOW data: interval {dt:.2f}s > limit {self.slow_threshold:.2f}s; ignoring until stable.",
                    file=sys.stderr,
                    flush=True,
                )
            else:
                self._warn_throttled(
                    f"[protect] SLOW data continues: interval {dt:.2f}s > {self.slow_threshold:.2f}s."
                )
            self.state = "SLOW"
            return False, f"slow ({dt:.2f}s)"

        # 4. Healthy timing: require recovery_samples consecutive good frames after any fault
        self.consecutive_good += 1
        if self.state != "OK":
            if self.consecutive_good >= self.recovery_samples:
                print(
                    f"[info] Recovered ({self.consecutive_good} consecutive healthy frames); resuming brightness control.",
                    flush=True,
                )
                self.state = "OK"
                self.fallback_applied = False
                return True, "ok"
            return False, f"recovering ({self.consecutive_good}/{self.recovery_samples})"

        return True, "ok"


DEFAULT_CALIBRATED_CURVE = "0.0:40,3.6:60,6.7:70,16.0:84,32.0:95,165.0:100"


def parse_curve_spec(spec: str) -> list[tuple[float, float]]:
    """Parse 'raw:bri,raw:bri,...' sorted by raw ascending."""
    points: list[tuple[float, float]] = []
    for item in spec.split(","):
        item = item.strip()
        if not item:
            continue
        if ":" not in item:
            raise ValueError(f"Invalid curve point '{item}'; expected raw:brightness")
        raw_s, bri_s = item.split(":", 1)
        raw_v = float(raw_s.strip())
        bri_v = max(0.0, min(100.0, float(bri_s.strip())))
        points.append((raw_v, bri_v))
    if len(points) < 2:
        raise ValueError("Curve must contain at least 2 raw:brightness points.")
    points.sort(key=lambda p: p[0])
    return points


def compute_curve_details(
    raw: float,
    curve_points: list[tuple[float, float]],
) -> tuple[float, float, int]:
    """Piecewise log10(raw + 1) interpolation between calibrated anchor points.

    Returns (log_pos, segment_frac, target_brightness).
    """
    log_raw = math.log10(max(0.0, raw) + 1.0)
    if raw <= curve_points[0][0]:
        return log_raw, 0.0, int(round(curve_points[0][1]))
    if raw >= curve_points[-1][0]:
        return log_raw, 1.0, int(round(curve_points[-1][1]))

    for (r0, b0), (r1, b1) in zip(curve_points, curve_points[1:]):
        if r0 <= raw <= r1:
            lr0 = math.log10(max(0.0, r0) + 1.0)
            lr1 = math.log10(max(0.0, r1) + 1.0)
            frac = 0.0 if lr1 <= lr0 else (log_raw - lr0) / (lr1 - lr0)
            bri = b0 + frac * (b1 - b0)
            return log_raw, frac, int(round(max(0.0, min(100.0, bri))))

    return log_raw, 1.0, int(round(curve_points[-1][1]))


class MedianPreFilter:
    """Rolling median pre-filter to reject PWM/flicker beat spikes and transient shadows."""

    def __init__(self, size: int = 7) -> None:
        self.size = max(1, int(size))
        self._buf: collections.deque[float] = collections.deque(maxlen=self.size)

    def clear(self) -> None:
        self._buf.clear()

    def add(self, value: float) -> float:
        self._buf.append(float(value))
        return float(statistics.median(self._buf))


class WeightedMovingAverage:
    """Time-based moving average over a sliding window that weights newer values higher.

    Uses a linear recency weight:
        w = max(0.0, 1.0 - age / window_seconds)
    so the newest reading has weight 1.0 and readings fade smoothly to 0.0 at window_seconds,
    preventing sudden jumps when old samples expire.
    """

    def __init__(self, window_seconds: float = 30.0) -> None:
        self.window_seconds = max(0.1, float(window_seconds))
        self._samples: collections.deque[tuple[float, float]] = collections.deque()

    def clear(self) -> None:
        self._samples.clear()

    def add(self, value: float, timestamp: float) -> tuple[float, int]:
        self._samples.append((timestamp, float(value)))
        self._prune(timestamp)
        return self.value(timestamp)

    def _prune(self, now: float) -> None:
        cutoff = now - self.window_seconds
        while self._samples and self._samples[0][0] < cutoff:
            self._samples.popleft()

    def value(self, now: float) -> tuple[float, int]:
        self._prune(now)
        if not self._samples:
            return 0.0, 0
        weighted_sum = 0.0
        total_weight = 0.0
        for ts, val in self._samples:
            age = max(0.0, now - ts)
            weight = max(0.0, 1.0 - (age / self.window_seconds))
            if weight <= 0.0:
                continue
            weighted_sum += val * weight
            total_weight += weight
        if total_weight <= 0.0:
            return float(self._samples[-1][1]), len(self._samples)
        return weighted_sum / total_weight, len(self._samples)


def compute_brightness_details(
    raw: float,
    raw_min: float,
    raw_max: float,
    bri_min: int,
    bri_max: int,
    gamma: float,
) -> tuple[float, float, int]:
    """Return (norm, curved, target_brightness) for a raw sensor value."""
    if raw_max <= raw_min:
        return 1.0, 1.0, bri_max

    norm = (raw - raw_min) / (raw_max - raw_min)
    norm = max(0.0, min(1.0, norm))

    curved = math.pow(norm, gamma)
    bri = bri_min + curved * (bri_max - bri_min)
    target = int(round(max(bri_min, min(bri_max, bri))))
    return norm, curved, target


def map_light_to_brightness(
    raw: float,
    raw_min: float,
    raw_max: float,
    bri_min: int,
    bri_max: int,
    gamma: float,
) -> int:
    """Map raw sensor reading to monitor brightness using a perceptual curve."""
    _, _, target = compute_brightness_details(raw, raw_min, raw_max, bri_min, bri_max, gamma)
    return target


def detect_ddc_buses(timeout_s: float = 10.0) -> list[int]:
    """Return valid DDC/CI I2C bus numbers from `ddcutil detect --brief`."""
    try:
        res = subprocess.run(
            ["ddcutil", "detect", "--brief"],
            check=False,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
            timeout=timeout_s,
        )
    except (FileNotFoundError, subprocess.TimeoutExpired):
        return []

    buses: list[int] = []
    in_valid_display = False
    for line in res.stdout.splitlines():
        stripped = line.strip()
        if stripped.startswith("Display "):
            in_valid_display = True
            continue
        if stripped.startswith("Invalid display"):
            in_valid_display = False
            continue
        if in_valid_display:
            m = re.search(r"/dev/i2c-(\d+)", stripped)
            if m:
                bus = int(m.group(1))
                if bus not in buses:
                    buses.append(bus)
                in_valid_display = False
    return buses


def _ddc_targets(displays: list[str], buses: list[int], fast_mode: bool) -> list[tuple[str, list[str]]]:
    """Build (target_key, extra_args) pairs for ddcutil."""
    fast_flags = ["--noverify", "--sleep-multiplier", "0.1"] if fast_mode else []
    if buses:
        return [(f"bus={b}", ["--bus", str(b), *fast_flags]) for b in buses]
    if displays:
        return [(f"display={d}", ["--display", d, *fast_flags]) for d in displays]
    return [("default", fast_flags)]


def set_monitor_brightness_detailed(
    brightness: int,
    displays: list[str],
    buses: list[int],
    dry_run: bool,
    ddc_timeout: float,
    fast_mode: bool = True,
    skip_targets: Optional[set[str]] = None,
) -> dict[str, tuple[bool, float, str]]:
    """Set monitor brightness via ddcutil for each non-skipped target.

    Returns mapping: target_key -> (ok, elapsed_s, status_reason)
    where status_reason is "" on success, "timeout", or an error message.
    """
    skip = skip_targets or set()
    results: dict[str, tuple[bool, float, str]] = {}
    for key, extra in _ddc_targets(displays, buses, fast_mode):
        if key in skip:
            continue
        cmd = ["ddcutil", *extra, "setvcp", "10", str(brightness)]
        if dry_run:
            print(f"[dry-run] {' '.join(cmd)}", flush=True)
            results[key] = (True, 0.0, "")
            continue
        t0 = time.monotonic()
        try:
            subprocess.run(
                cmd,
                check=True,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.PIPE,
                timeout=ddc_timeout,
            )
            elapsed = time.monotonic() - t0
            results[key] = (True, elapsed, "")
        except FileNotFoundError:
            sys.exit("ddcutil not found in PATH.")
        except subprocess.TimeoutExpired:
            elapsed = time.monotonic() - t0
            print(f"[warn] {' '.join(cmd)} timed out after {ddc_timeout:.1f}s", file=sys.stderr, flush=True)
            results[key] = (False, elapsed, "timeout")
        except subprocess.CalledProcessError as exc:
            elapsed = time.monotonic() - t0
            err = exc.stderr.decode(errors="ignore").strip()
            print(f"[warn] {' '.join(cmd)} failed: {err}", file=sys.stderr, flush=True)
            results[key] = (False, elapsed, err or f"exit {exc.returncode}")

    return results


def set_monitor_brightness(
    brightness: int,
    displays: list[str],
    buses: list[int],
    dry_run: bool,
    ddc_timeout: float,
    fast_mode: bool = True,
) -> bool:
    """Set monitor brightness via ddcutil. Returns True if all calls succeeded."""
    results = set_monitor_brightness_detailed(
        brightness, displays, buses, dry_run, ddc_timeout, fast_mode
    )
    return all(ok for ok, _, _ in results.values())


class AsyncDDCWriter:
    """Non-blocking background ddcutil writer with cached fast --bus targets.

    Caches valid I2C buses from `ddcutil detect --brief` so writes take ~70 ms
    instead of ~1.4 s, refreshes the cache automatically on monitor hot-plug,
    and quarantines misbehaving/slow monitors until service restart so they
    cannot stall or spam healthy monitors.
    """

    def __init__(
        self,
        displays: list[str],
        explicit_buses: list[int],
        dry_run: bool,
        ddc_timeout: float,
        min_interval_s: float = 0.08,
        ramp_step: int = 4,
        urgent_ramp_step: int = 8,
        fast_mode: bool = True,
        slow_threshold_s: float = 1.0,
        max_strikes: int = 3,
    ) -> None:
        self.displays = displays
        self.explicit_buses = list(explicit_buses)
        self.dry_run = dry_run
        self.ddc_timeout = ddc_timeout
        self.min_interval_s = max(0.0, min_interval_s)
        self.ramp_step = max(1, int(ramp_step))
        self.urgent_ramp_step = max(1, int(urgent_ramp_step))
        self.fast_mode = fast_mode
        self.slow_threshold_s = max(0.1, float(slow_threshold_s))
        self.max_strikes = max(1, int(max_strikes))

        self._lock = threading.Lock()
        self._wake = threading.Event()
        self._stop = threading.Event()
        self._auto_detect = not self.explicit_buses and not self.displays
        self._buses_dirty = self._auto_detect
        self._cached_buses: list[int] = list(self.explicit_buses)
        self._pending: Optional[int] = None
        self._pending_urgent = False
        self._last_applied: Optional[int] = None
        self._thread: Optional[threading.Thread] = None
        self._quarantined: dict[str, str] = {}
        self._fail_strikes: dict[str, int] = {}
        self._slow_strikes: dict[str, int] = {}
        self._all_quarantined_logged = False

    @property
    def target_or_applied(self) -> Optional[int]:
        with self._lock:
            return self._pending if self._pending is not None else self._last_applied

    @property
    def quarantined(self) -> dict[str, str]:
        with self._lock:
            return dict(self._quarantined)

    def _quarantine(self, key: str, reason: str) -> None:
        with self._lock:
            if key in self._quarantined:
                return
            self._quarantined[key] = reason
            self._fail_strikes.pop(key, None)
            self._slow_strikes.pop(key, None)
        print(
            f"[ddc] QUARANTINE {key}: {reason} — ignoring this monitor until service restart",
            file=sys.stderr,
            flush=True,
        )

    def _record_results(self, results: dict[str, tuple[bool, float, str]]) -> bool:
        """Update per-monitor health tracking. Returns True if at least one monitor succeeded."""
        any_ok = False
        for key, (ok, elapsed, err) in results.items():
            # In auto-detect mode, "default" is only a temporary uncached fallback
            # (e.g. when /dev/i2c-* ACLs weren't ready at startup). Never quarantine it,
            # because scanning all buses without --bus is inherently slow (>1.0s).
            is_auto_fallback = self._auto_detect and key == "default"
            if not ok:
                if is_auto_fallback:
                    self._slow_strikes[key] = 0
                    print(
                        f"[ddc] {key} (uncached fallback) failed: {err}; will re-detect buses",
                        file=sys.stderr,
                        flush=True,
                    )
                    continue
                if err == "timeout":
                    self._quarantine(key, f"timed out after {elapsed:.2f}s (limit {self.ddc_timeout:.1f}s)")
                else:
                    strikes = self._fail_strikes.get(key, 0) + 1
                    self._fail_strikes[key] = strikes
                    self._slow_strikes[key] = 0
                    print(
                        f"[ddc] {key} failure {strikes}/{self.max_strikes}: {err}",
                        file=sys.stderr,
                        flush=True,
                    )
                    if strikes >= self.max_strikes:
                        self._quarantine(key, f"{strikes} consecutive DDC errors (last: {err})")
                continue

            any_ok = True
            self._fail_strikes[key] = 0
            if is_auto_fallback:
                self._slow_strikes[key] = 0
                if not self.dry_run and elapsed >= self.slow_threshold_s:
                    print(
                        f"[ddc] {key} (uncached fallback) was slow ({elapsed:.2f}s); "
                        "will re-detect buses to cache fast --bus target",
                        flush=True,
                    )
                continue
            if not self.dry_run and elapsed >= self.slow_threshold_s:
                strikes = self._slow_strikes.get(key, 0) + 1
                self._slow_strikes[key] = strikes
                print(
                    f"[ddc] {key} slow response {strikes}/{self.max_strikes}: "
                    f"{elapsed:.2f}s >= {self.slow_threshold_s:.2f}s",
                    file=sys.stderr,
                    flush=True,
                )
                if strikes >= self.max_strikes:
                    self._quarantine(
                        key,
                        f"{strikes} consecutive slow DDC responses "
                        f"({elapsed:.2f}s >= {self.slow_threshold_s:.2f}s)",
                    )
            else:
                self._slow_strikes[key] = 0
        return any_ok

    def invalidate_buses(self, reason: str = "monitor change") -> None:
        """Mark cached DDC buses stale so they are re-detected on the next cycle."""
        if self.explicit_buses or self.displays:
            return
        with self._lock:
            self._buses_dirty = True
            self._all_quarantined_logged = False
        print(f"[ddc] Refreshing DDC buses ({reason})...", flush=True)
        self._wake.set()

    def _refresh_buses(self) -> list[int]:
        buses = detect_ddc_buses()
        with self._lock:
            self._cached_buses = buses
            self._buses_dirty = False
            quarantined = dict(self._quarantined)
        if buses:
            active = [b for b in buses if f"bus={b}" not in quarantined]
            skipped = [b for b in buses if f"bus={b}" in quarantined]
            if skipped:
                print(
                    f"[ddc] Active DDC buses: {active} (quarantined until restart: {skipped})",
                    flush=True,
                )
            else:
                print(f"[ddc] Active DDC buses: {buses}", flush=True)
        else:
            print("[warn] No valid DDC buses detected; falling back to default ddcutil target.", file=sys.stderr, flush=True)
        return buses

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="ddc-writer", daemon=True)
        self._thread.start()

    def stop(self, timeout_s: float = 3.0) -> None:
        self._stop.set()
        self._wake.set()
        if self._thread is not None:
            self._thread.join(timeout=timeout_s)
            self._thread = None

    def submit(self, brightness: int, urgent: bool = False) -> None:
        with self._lock:
            if self._pending == brightness and (not urgent or self._pending_urgent):
                return
            if self._pending is None and self._last_applied == brightness:
                return
            self._pending = brightness
            if urgent:
                self._pending_urgent = True
        self._wake.set()

    def _run(self) -> None:
        last_write_at = 0.0
        while not self._stop.is_set():
            with self._lock:
                dirty = self._buses_dirty
            if dirty and not self.explicit_buses and not self.displays:
                self._refresh_buses()

            with self._lock:
                target = self._pending
                urgent = self._pending_urgent
                current = self._last_applied
                buses = list(self._cached_buses)
                quarantined_keys = set(self._quarantined.keys())

            if target is None or (current is not None and target == current):
                with self._lock:
                    if self._pending == target:
                        self._pending = None
                        self._pending_urgent = False
                self._wake.wait()
                self._wake.clear()
                continue

            now = time.monotonic()
            wait_rem = (last_write_at + self.min_interval_s) - now
            if wait_rem > 0 and last_write_at > 0:
                if self._stop.wait(timeout=wait_rem):
                    break
                with self._lock:
                    target = self._pending
                    urgent = self._pending_urgent
                    current = self._last_applied
                    buses = list(self._cached_buses)
                    quarantined_keys = set(self._quarantined.keys())
                if target is None or (current is not None and target == current):
                    continue

            active_targets = [
                k for k, _ in _ddc_targets(self.displays, buses, self.fast_mode)
                if k not in quarantined_keys
            ]
            if not active_targets:
                with self._lock:
                    already_logged = self._all_quarantined_logged
                    self._all_quarantined_logged = True
                    self._pending = None
                    self._pending_urgent = False
                if not already_logged:
                    print(
                        "[ddc] All detected DDC monitors are quarantined until service restart.",
                        file=sys.stderr,
                        flush=True,
                    )
                self._wake.wait()
                self._wake.clear()
                continue

            # Compute next intermediate step for a smooth transition (first write jumps directly)
            if current is None:
                next_val = target
            else:
                step = self.urgent_ramp_step if urgent else self.ramp_step
                diff = target - current
                if abs(diff) <= step:
                    next_val = target
                else:
                    next_val = current + (step if diff > 0 else -step)

            used_fallback = self._auto_detect and not buses
            results = set_monitor_brightness_detailed(
                next_val,
                self.displays,
                buses,
                self.dry_run,
                self.ddc_timeout,
                self.fast_mode,
                skip_targets=quarantined_keys,
            )
            any_ok = self._record_results(results)

            # Re-scan buses if every attempted monitor failed; only retry immediately
            # when bus detection actually discovered concrete bus targets (avoids
            # double-striking uncached "default" in the same millisecond on EACCES).
            if not any_ok and self._auto_detect:
                new_buses = self._refresh_buses()
                with self._lock:
                    quarantined_keys = set(self._quarantined.keys())
                if new_buses:
                    buses = new_buses
                    used_fallback = False
                    retry_targets = [
                        k for k, _ in _ddc_targets(self.displays, buses, self.fast_mode)
                        if k not in quarantined_keys
                    ]
                    if retry_targets:
                        results = set_monitor_brightness_detailed(
                            next_val,
                            self.displays,
                            buses,
                            self.dry_run,
                            self.ddc_timeout,
                            self.fast_mode,
                            skip_targets=quarantined_keys,
                        )
                        any_ok = self._record_results(results)
                else:
                    with self._lock:
                        self._buses_dirty = True
            elif used_fallback:
                # A write succeeded on uncached "default"; re-detect on the next cycle
                # so future writes switch to fast cached --bus targets (~70 ms).
                with self._lock:
                    self._buses_dirty = True

            last_write_at = time.monotonic()
            if any_ok:
                ok_keys = [k for k, (ok, _, _) in results.items() if ok]
                with self._lock:
                    self._last_applied = next_val
                    still_pending = self._pending
                    if still_pending == next_val:
                        self._pending = None
                        self._pending_urgent = False
                if not self.dry_run:
                    bus_tag = f" [{','.join(ok_keys)}]" if ok_keys else ""
                    if next_val == target:
                        print(f"[ddc] setvcp 10 {next_val}{bus_tag}", flush=True)
                    else:
                        print(f"[ddc] setvcp 10 {next_val}{bus_tag} (ramp -> {target}%)", flush=True)
            else:
                # Avoid tight retry loop if remaining monitors are unreachable
                self._stop.wait(timeout=2.0 if used_fallback else 1.0)


class AsyncLightmapReader:
    """Runs the lightweight C drm_lightmap helper in the background and tracks per-monitor luma/RGB."""

    def __init__(
        self,
        binary: str,
        interval_spec: str = "auto",
        on_update: Optional[object] = None,
        on_connectors_changed: Optional[object] = None,
        connector: Optional[str] = None,
    ) -> None:
        self.binary = binary
        self.interval_spec = str(interval_spec).strip() or "auto"
        self.interval_s = 0.016 if self.interval_spec == "auto" else max(0.01, float(self.interval_spec))
        self._on_update = on_update
        self._on_connectors_changed = on_connectors_changed
        self._connector = connector
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._proc: Optional[subprocess.Popen[str]] = None
        self._thread: Optional[threading.Thread] = None
        self._latest: dict[str, dict] = {}
        self._last_seen_at: dict[str, float] = {}
        self._active_connectors: frozenset[str] = frozenset()
        self._last_score: float = 0.0
        self.available = False

    def start(self) -> None:
        if not self.binary or not (os.path.isfile(self.binary) and os.access(self.binary, os.X_OK)):
            return
        self.available = True
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="drm-lightmap", daemon=True)
        self._thread.start()

    def stop(self, timeout_s: float = 2.0) -> None:
        self._stop.set()
        proc = self._proc
        if proc is not None and proc.poll() is None:
            try:
                proc.terminate()
                proc.wait(timeout=1.0)
            except Exception:
                try:
                    proc.kill()
                except Exception:
                    pass
        if self._thread is not None:
            self._thread.join(timeout=timeout_s)
            self._thread = None

    def get(self, connector: Optional[str] = None) -> Optional[dict]:
        with self._lock:
            if not self._latest:
                return None
            if connector and connector in self._latest:
                return dict(self._latest[connector])
            # Fallback: prefer HDMI-A-2 if present, else first available
            if "HDMI-A-2" in self._latest:
                return dict(self._latest["HDMI-A-2"])
            first_key = next(iter(self._latest))
            return dict(self._latest[first_key])

    def _run(self) -> None:
        interval_arg = "auto" if self.interval_spec == "auto" else f"{self.interval_s:.3f}"
        cmd = [
            self.binary,
            "--interval",
            interval_arg,
            "--change-threshold",
            "0.30",
            "--heartbeat",
            "5.0",
        ]
        backoff_s = 2.0
        max_backoff_s = 30.0
        retrying = False

        while not self._stop.is_set():
            started_at = time.monotonic()
            saw_sample = False
            proc: Optional[subprocess.Popen[str]] = None
            try:
                proc = subprocess.Popen(
                    cmd,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.DEVNULL,
                    text=True,
                    bufsize=1,
                )
                self._proc = proc
            except OSError as exc:
                print(f"[warn] drm_lightmap disabled ({exc})", file=sys.stderr, flush=True)
                self.available = False
                return

            try:
                assert proc.stdout is not None
                for line in proc.stdout:
                    if self._stop.is_set():
                        break
                    line = line.strip()
                    if not line.startswith("{"):
                        continue
                    try:
                        data = json.loads(line)
                        conn = data.get("connector")
                        if isinstance(conn, str):
                            if not saw_sample:
                                saw_sample = True
                                if retrying:
                                    print("[info] drm_lightmap recovered and streaming.", flush=True)
                                    retrying = False
                            now_m = time.monotonic()
                            changed_set: Optional[tuple[frozenset[str], frozenset[str]]] = None
                            with self._lock:
                                self._latest[conn] = data
                                self._last_seen_at[conn] = now_m
                                # Prune connectors silent past 2x heartbeat (unplugged monitor)
                                stale_after = max(12.0, self.interval_s * 6.0)
                                current = frozenset(
                                    k for k, ts in self._last_seen_at.items() if now_m - ts <= stale_after
                                )
                                if current != self._active_connectors:
                                    if self._active_connectors:
                                        changed_set = (self._active_connectors, current)
                                    self._active_connectors = current
                                    for k in list(self._latest.keys()):
                                        if k not in current:
                                            self._latest.pop(k, None)
                                            self._last_seen_at.pop(k, None)
                            if changed_set is not None and callable(self._on_connectors_changed):
                                self._on_connectors_changed(changed_set[0], changed_set[1])
                            # Immediately wake main loop when tracked monitor jumps brighter (flashbang)
                            if callable(self._on_update) and (
                                self._connector is None or conn == self._connector
                            ):
                                mean_l = float(data.get("luma_mean", 0.0))
                                p90_l = float(data.get("luma_p90", mean_l))
                                score = 0.65 * mean_l + 0.35 * p90_l
                                prev = self._last_score
                                self._last_score = score
                                if score - prev >= 0.04 or (score > 0.10 and score < prev - 0.08):
                                    self._on_update()
                    except json.JSONDecodeError:
                        continue
            finally:
                rc = proc.wait()
                self._proc = None

            if self._stop.is_set():
                break

            # Exit code 2 means unsupported GPU or no /dev/dri/card* device (permanent).
            if rc == 2 and not saw_sample:
                print(
                    "[warn] drm_lightmap reported unsupported/unavailable GPU (exit 2); "
                    "continuing with ambient-only control.",
                    file=sys.stderr,
                    flush=True,
                )
                self.available = False
                return

            if saw_sample or (time.monotonic() - started_at) >= 10.0:
                backoff_s = 2.0

            retrying = True
            print(
                f"[warn] drm_lightmap exited unexpectedly (rc={rc}); retrying in {backoff_s:.0f}s...",
                file=sys.stderr,
                flush=True,
            )
            if self._stop.wait(timeout=backoff_s):
                break
            backoff_s = min(max_backoff_s, backoff_s * 2.0)


def compute_content_skew(
    ambient_target: int,
    sample: Optional[dict],
    content_ref: float,
    max_skew: float,
) -> tuple[int, float]:
    """Compute aggressive negative brightness skew when bright screen content pops up.

    Returns (skew_pct_int, blended_luma_score).
    """
    if sample is None or max_skew <= 0.0:
        return 0, 0.0

    luma_mean = float(sample.get("luma_mean", 0.0))
    luma_p90 = float(sample.get("luma_p90", luma_mean))
    score = 0.65 * luma_mean + 0.35 * luma_p90
    if score <= content_ref:
        return 0, score

    excess = (score - content_ref) / max(0.01, 1.0 - content_ref)
    excess = max(0.0, min(1.0, excess))

    # Apply stronger skew in dim rooms, gentler in bright rooms so pages stay readable
    room_norm = max(0.0, min(1.0, (ambient_target - 40.0) / 60.0))
    room_factor = 1.0 - 0.6 * room_norm
    skew = -max_skew * math.pow(excess, 0.6) * room_factor
    return int(round(skew)), score


def apply_fallback_if_configured(
    monitor: ProtectionMonitor,
    fallback_brightness: Optional[int],
    ddc_writer: AsyncDDCWriter,
) -> Optional[int]:
    if fallback_brightness is None or monitor.fallback_applied:
        return None
    val = max(0, min(100, fallback_brightness))
    print(f"[protect] Applying fallback brightness: {val}%", file=sys.stderr, flush=True)
    ddc_writer.submit(val)
    monitor.fallback_applied = True
    return val


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(
        description="Control Linux monitor brightness via ddcutil using an ALS-PT19 on DigiUSB."
    )
    p.add_argument(
        "--curve",
        type=str,
        default=DEFAULT_CALIBRATED_CURVE,
        help=(
            "Piecewise log10(raw+1) anchor curve 'raw:bri,...' "
            f"(default: {DEFAULT_CALIBRATED_CURVE}). Set to '' to use --raw-min/--raw-max/--gamma."
        ),
    )
    p.add_argument("--raw-min", type=float, default=10.0, help="Raw ADC value for darkest room (default: 10)")
    p.add_argument("--raw-max", type=float, default=650.0, help="Raw ADC value for brightest room (default: 650)")
    p.add_argument("--bri-min", type=int, default=50, help="Minimum monitor brightness 0-100 (default: 50)")
    p.add_argument("--bri-max", type=int, default=100, help="Maximum monitor brightness 0-100 (default: 100)")
    p.add_argument(
        "--gamma",
        type=float,
        default=0.5,
        help="Response curve exponent (<1 brighter in dim rooms, 1 linear, >1 dimmer) (default: 0.5)",
    )
    p.add_argument(
        "--median-samples",
        type=int,
        default=7,
        help="Rolling median pre-filter window in samples to reject flicker/spikes (default: 7)",
    )
    p.add_argument(
        "--window-seconds",
        type=float,
        default=30.0,
        help="Time-based weighted moving average window in seconds; newer values weighted higher (default: 30.0)",
    )
    p.add_argument("--hysteresis", type=int, default=3, help="Min brightness delta to trigger DDC write (default: 3)")
    p.add_argument(
        "--confirm-seconds",
        type=float,
        default=2.0,
        help="Seconds a brightness change beyond hysteresis must persist before writing DDC (default: 2.0)",
    )
    p.add_argument(
        "--ramp-step",
        type=int,
        default=4,
        help="Max brightness %% change per DDC ramp step for smooth transitions (default: 4)",
    )
    p.add_argument(
        "--urgent-ramp-step",
        type=int,
        default=8,
        help="Max brightness %% change per DDC step on urgent flashbang dims (default: 8)",
    )
    p.add_argument(
        "--min-ddc-interval",
        type=float,
        default=0.08,
        help="Minimum seconds between consecutive DDC ramp steps (default: 0.08)",
    )
    p.add_argument("--interval", type=float, default=0.25, help="Main loop check interval in seconds (default: 0.25)")
    p.add_argument(
        "--stale-timeout",
        type=float,
        default=5.0,
        help="Seconds without fresh data before entering STALE state (default: 5.0)",
    )
    p.add_argument(
        "--slow-threshold",
        type=float,
        default=4.0,
        help="Max allowed seconds between consecutive frames before entering SLOW state (default: 4.0)",
    )
    p.add_argument(
        "--recovery-samples",
        type=int,
        default=3,
        help="Consecutive healthy frames required to resume after disconnect/stale/slow (default: 3)",
    )
    p.add_argument(
        "--fallback-brightness",
        type=int,
        default=None,
        help="Optional brightness (0-100) to apply during disconnect/stale. Omit to hold last value.",
    )
    p.add_argument(
        "--usb-poll-ms",
        type=int,
        default=80,
        help="Idle USB poll interval in ms when DigiUSB buffer is empty (default: 80)",
    )
    p.add_argument(
        "--usb-timeout-ms",
        type=int,
        default=250,
        help="USB control transfer timeout in ms for background reader thread (default: 250)",
    )
    p.add_argument(
        "--ddc-timeout",
        type=float,
        default=5.0,
        help="Timeout in seconds for each ddcutil command (default: 5.0)",
    )
    p.add_argument(
        "--ddc-slow-threshold",
        type=float,
        default=1.0,
        help="Seconds above which a single ddcutil write counts as slow (default: 1.0)",
    )
    p.add_argument(
        "--ddc-max-strikes",
        type=int,
        default=3,
        help="Consecutive slow/failed DDC writes before quarantining a monitor until restart (default: 3)",
    )
    p.add_argument(
        "--display",
        action="append",
        default=[],
        help="ddcutil display number (repeatable). Omit to auto-detect cached I2C buses.",
    )
    p.add_argument(
        "--bus",
        action="append",
        type=int,
        default=[],
        help="Explicit I2C bus number for ddcutil (repeatable, e.g. --bus 2). Omit to auto-detect.",
    )
    p.add_argument(
        "--lightmap-bin",
        type=str,
        default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "drm_lightmap"),
        help="Path to drm_lightmap helper binary (set to '' to disable screen content skew)",
    )
    p.add_argument(
        "--lightmap-connector",
        type=str,
        default="HDMI-A-2",
        help="DRM connector name to track for content skew (default: HDMI-A-2)",
    )
    p.add_argument(
        "--lightmap-interval",
        type=str,
        default="auto",
        help="Sampling interval in seconds for drm_lightmap, or 'auto' to match each monitor's refresh rate (default: auto)",
    )
    p.add_argument(
        "--content-ref",
        type=float,
        default=0.05,
        help="Linear luminance baseline (dark screen) above which skew activates (default: 0.05)",
    )
    p.add_argument(
        "--content-skew-max",
        type=float,
        default=25.0,
        help="Max negative brightness skew %% for full-white content in a dim room (default: 25.0)",
    )
    p.add_argument("--dry-run", action="store_true", help="Print readings and target brightness without calling ddcutil")
    p.add_argument("--verbose", action="store_true", help="Log every sensor reading")
    return p.parse_args()


def main() -> int:
    args = parse_args()
    curve_points: Optional[list[tuple[float, float]]] = None
    if args.curve.strip():
        try:
            curve_points = parse_curve_spec(args.curve)
        except ValueError as exc:
            sys.exit(f"Invalid --curve: {exc}")

    reader = AsyncDigiUSBReader(
        usb_timeout_ms=args.usb_timeout_ms,
        poll_sleep_s=max(0.01, args.usb_poll_ms / 1000.0),
    )
    ddc_writer = AsyncDDCWriter(
        displays=args.display,
        explicit_buses=args.bus,
        dry_run=args.dry_run,
        ddc_timeout=args.ddc_timeout,
        min_interval_s=args.min_ddc_interval,
        ramp_step=args.ramp_step,
        urgent_ramp_step=args.urgent_ramp_step,
        slow_threshold_s=args.ddc_slow_threshold,
        max_strikes=args.ddc_max_strikes,
    )

    def _on_monitors_changed(old_conns: frozenset[str], new_conns: frozenset[str]) -> None:
        added = sorted(new_conns - old_conns)
        removed = sorted(old_conns - new_conns)
        ddc_writer.invalidate_buses(f"monitors changed: +{added} -{removed}")

    lightmap = AsyncLightmapReader(
        binary=args.lightmap_bin,
        interval_spec=args.lightmap_interval,
        on_update=reader.wake,
        on_connectors_changed=_on_monitors_changed,
        connector=args.lightmap_connector,
    )
    monitor = ProtectionMonitor(
        stale_timeout=args.stale_timeout,
        slow_threshold=args.slow_threshold,
        recovery_samples=args.recovery_samples,
    )
    median_filter = MedianPreFilter(size=args.median_samples)
    smoother = WeightedMovingAverage(window_seconds=args.window_seconds)

    committed_brightness: Optional[int] = None
    last_amb_target: Optional[int] = None
    pending_dir: int = 0
    pending_since: Optional[float] = None
    was_connected = False

    def reset_filters() -> None:
        nonlocal pending_dir, pending_since, last_amb_target
        median_filter.clear()
        smoother.clear()
        pending_dir = 0
        pending_since = None
        last_amb_target = None

    def evaluate_and_apply(
        amb_target: int,
        ts: float,
        log_prefix: str = "",
        force_log: bool = False,
    ) -> None:
        nonlocal committed_brightness, pending_dir, pending_since
        lm_sample = lightmap.get(args.lightmap_connector)
        skew, content_score = compute_content_skew(
            amb_target, lm_sample, args.content_ref, args.content_skew_max
        )
        target = max(10, min(100, amb_target + skew))
        lm_info = (
            f" amb={amb_target}% scr={content_score:.2f} skew={skew:+d}%"
            if lm_sample is not None
            else ""
        )

        # Stage 3: hysteresis + asymmetric debounce:
        #   - Downward bright-window flashbang (skew <= -4 and delta < 0): INSTANT (0.0s, urgent=True)
        #   - Large jumps (|delta| >= 8): fast (0.5s)
        #   - Normal changes: calm (confirm_seconds, default 2.0s)
        will_apply = False
        urgent = False
        if committed_brightness is None:
            will_apply = True
            action = "set (initial)"
            pending_dir = 0
            pending_since = None
        else:
            delta = target - committed_brightness
            if abs(delta) < args.hysteresis:
                pending_dir = 0
                pending_since = None
                action = f"hold (last={committed_brightness}%, delta={delta:+d} < {args.hysteresis})"
            elif skew <= -4 and delta < 0:
                will_apply = True
                urgent = True
                pending_dir = 0
                pending_since = None
                action = f"set URGENT flashbang dim (delta={delta:+d})"
            else:
                direction = 1 if delta > 0 else -1
                if direction != pending_dir or pending_since is None:
                    pending_dir = direction
                    pending_since = ts
                held_for = ts - pending_since
                needed = 0.5 if abs(delta) >= 8 else args.confirm_seconds
                if held_for >= needed:
                    will_apply = True
                    pending_dir = 0
                    pending_since = None
                    action = f"set (delta={delta:+d}, confirmed {held_for:.1f}s)"
                else:
                    action = (
                        f"confirming (last={committed_brightness}%, delta={delta:+d}, "
                        f"{held_for:.1f}/{needed:.1f}s)"
                    )

        if will_apply or ((args.verbose or args.dry_run) and force_log):
            print(f"{log_prefix}{lm_info}] -> target={target:3d}% ({action})", flush=True)

        if will_apply:
            committed_brightness = target
            ddc_writer.submit(target, urgent=urgent)

    mode_cfg = (
        f"curve={args.curve}"
        if curve_points is not None
        else f"range={args.raw_min:g}..{args.raw_max:g}->{args.min_brightness}..{args.max_brightness}% gamma={args.gamma:g}"
    )
    print(
        f"[info] Config: {mode_cfg} window={args.window_seconds:g}s median={args.median_samples} "
        f"hyst={args.hysteresis} confirm={args.confirm_seconds:g}s "
        f"ramp={args.ramp_step}/{args.urgent_ramp_step} "
        f"ddc_timeout={args.ddc_timeout:g}s ddc_slow={args.ddc_slow_threshold:g}s "
        f"ddc_max_strikes={args.ddc_max_strikes} slow_thresh={args.slow_threshold:g}s "
        f"stale={args.stale_timeout:g}s verbose={args.verbose}",
        flush=True,
    )
    print("Waiting for Digispark DigiUSB (16c0:05df) [non-blocking reader + async DDC]...", flush=True)
    reader.start()
    lightmap.start()
    if lightmap.available:
        print(f"[info] drm_lightmap enabled ({args.lightmap_bin}, connector={args.lightmap_connector}, max_skew=-{args.content_skew_max:.0f}%)", flush=True)
    ddc_writer.start()
    try:
        while True:
            connected, frames, err = reader.poll_frames()
            now = time.monotonic()

            if err is not None:
                if err.startswith("FATAL_NO_BACKEND:"):
                    sys.exit(f"No libusb backend available: {err}")
                reset_filters()
                monitor.mark_disconnected(err)
                fb = apply_fallback_if_configured(monitor, args.fallback_brightness, ddc_writer)
                if fb is not None:
                    committed_brightness = fb

            if not connected:
                was_connected = False
                fb = apply_fallback_if_configured(monitor, args.fallback_brightness, ddc_writer)
                if fb is not None:
                    committed_brightness = fb
                reader.wait_for_activity(timeout_s=1.0)
                continue

            if not was_connected:
                was_connected = True
                reset_filters()
                monitor.mark_connected()

            if not frames:
                # React immediately to a bright-window spike even between USB frames
                if last_amb_target is not None and lightmap.available:
                    evaluate_and_apply(
                        last_amb_target,
                        now,
                        log_prefix="[screen-spike ",
                        force_log=False,
                    )
                if monitor.check_stale(now):
                    reset_filters()
                    fb = apply_fallback_if_configured(monitor, args.fallback_brightness, ddc_writer)
                    if fb is not None:
                        committed_brightness = fb
                    if monitor.needs_force_reconnect(now):
                        monitor.mark_disconnected("stale timeout exceeded; forcing reconnect")
                        reader.request_reconnect()
                        was_connected = False
                reader.wait_for_activity(timeout_s=max(0.25, min(1.0, args.stale_timeout / 4.0)))
                continue

            for frame in frames:
                should_use, reason = monitor.evaluate_frame(frame)
                if not should_use:
                    if args.verbose or args.dry_run:
                        print(f"seq={frame.seq} raw={frame.value:5.1f} [skipped: {reason}]", flush=True)
                    if reason.startswith("slow"):
                        reset_filters()
                    continue

                # Stage 1: rolling median pre-filter (rejects PWM/flicker troughs & transient shadows)
                med = median_filter.add(frame.value)
                # Stage 2: 30s time-weighted moving average (smooth human-eye transition)
                avg, n_samples = smoother.add(med, frame.received_at)

                if curve_points is not None:
                    log_pos, frac, amb_target = compute_curve_details(avg, curve_points)
                    corr_info = f"log10={log_pos:.2f} seg={frac:.2f}"
                else:
                    norm, curved, amb_target = compute_brightness_details(
                        avg, args.raw_min, args.raw_max, args.bri_min, args.bri_max, args.gamma
                    )
                    corr_info = f"norm={norm:.3f} curve={curved:.3f}"

                last_amb_target = amb_target
                prefix = (
                    f"seq={str(frame.seq):>3s} raw={frame.value:5.1f} med={med:5.1f} "
                    f"wma{args.window_seconds:.0f}s(n={n_samples:2d})={avg:5.1f} [{corr_info}"
                )
                evaluate_and_apply(amb_target, frame.received_at, log_prefix=prefix, force_log=True)

            reader.wait_for_activity(timeout_s=max(0.25, min(1.0, args.stale_timeout / 4.0)))
    except KeyboardInterrupt:
        print("\nExiting.", flush=True)
    finally:
        reader.stop()
        lightmap.stop()
        ddc_writer.stop()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
