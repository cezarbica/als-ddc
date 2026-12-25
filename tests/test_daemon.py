#!/usr/bin/env python3
"""Unit tests for host/als_ddc_daemon.py (stdlib unittest, no hardware required)."""

from __future__ import annotations

import os
import sys
import types
import unittest

HOST_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "host"))
if HOST_DIR not in sys.path:
    sys.path.insert(0, HOST_DIR)

# Allow tests to run even on minimal environments without pyusb installed
if "usb" not in sys.modules:
    usb_mod = types.ModuleType("usb")
    usb_core = types.ModuleType("usb.core")
    usb_util = types.ModuleType("usb.util")
    usb_core.USBError = Exception
    usb_core.Device = object
    usb_core.find = lambda **kwargs: None
    usb_util.dispose_resources = lambda dev: None
    usb_util.CTRL_IN = 0x80
    usb_util.CTRL_TYPE_CLASS = 0x20
    usb_util.CTRL_RECIPIENT_DEVICE = 0x00
    usb_util.build_request_type = lambda direction, req_type, recipient: direction | req_type | recipient
    usb_mod.core = usb_core
    usb_mod.util = usb_util
    sys.modules["usb"] = usb_mod
    sys.modules["usb.core"] = usb_core
    sys.modules["usb.util"] = usb_util

import als_ddc_daemon as m  # noqa: E402


class TestFrameParser(unittest.TestCase):
    def test_ascii_decimal_frame(self) -> None:
        frame = m.DigiUSBReader._parse_raw_line(b"42,15.6")
        self.assertIsNotNone(frame)
        self.assertEqual(frame.seq, 42)
        self.assertAlmostEqual(frame.value, 15.6)

    def test_single_digit_ascii_seq_with_decimal(self) -> None:
        frame = m.DigiUSBReader._parse_raw_line(b"7,0.8")
        self.assertIsNotNone(frame)
        self.assertEqual(frame.seq, 7)
        self.assertAlmostEqual(frame.value, 0.8)

    def test_raw_byte_seq_legacy_int(self) -> None:
        frame = m.DigiUSBReader._parse_raw_line(bytes([0xCF]) + b",15")
        self.assertIsNotNone(frame)
        self.assertEqual(frame.seq, 0xCF)
        self.assertAlmostEqual(frame.value, 15.0)

    def test_legacy_value_only(self) -> None:
        frame = m.DigiUSBReader._parse_raw_line(b"123")
        self.assertIsNotNone(frame)
        self.assertIsNone(frame.seq)
        self.assertAlmostEqual(frame.value, 123.0)

    def test_rejects_out_of_range_and_garbage(self) -> None:
        self.assertIsNone(m.DigiUSBReader._parse_raw_line(b"1,2000.0"))
        self.assertIsNone(m.DigiUSBReader._parse_raw_line(b"1,-5.0"))
        self.assertIsNone(m.DigiUSBReader._parse_raw_line(b"1,nan"))
        self.assertIsNone(m.DigiUSBReader._parse_raw_line(b"not-a-frame"))
        self.assertIsNone(m.DigiUSBReader._parse_raw_line(b""))


class TestCurveAndFilters(unittest.TestCase):
    def test_parse_curve_spec_sorts_and_clamps(self) -> None:
        pts = m.parse_curve_spec("32.0:95, 0.0:40, 165.0:120")
        self.assertEqual(pts, [(0.0, 40.0), (32.0, 95.0), (165.0, 100.0)])

    def test_parse_curve_spec_invalid(self) -> None:
        with self.assertRaises(ValueError):
            m.parse_curve_spec("10:50")
        with self.assertRaises(ValueError):
            m.parse_curve_spec("bad,10:50")

    def test_compute_curve_details_clamps_and_interpolates(self) -> None:
        pts = m.parse_curve_spec("0.0:40,3.6:60,6.7:70,16.0:84,32.0:95,165.0:100")
        _, _, low = m.compute_curve_details(0.0, pts)
        _, _, exact = m.compute_curve_details(3.6, pts)
        _, _, mid = m.compute_curve_details(10.0, pts)
        _, _, high = m.compute_curve_details(500.0, pts)
        self.assertEqual(low, 40)
        self.assertEqual(exact, 60)
        self.assertTrue(70 < mid < 84)
        self.assertEqual(high, 100)

    def test_median_prefilter_rejects_spike(self) -> None:
        flt = m.MedianPreFilter(size=5)
        for v in [10.0, 10.0, 99.0, 10.0, 10.0]:
            out = flt.add(v)
        self.assertEqual(out, 10.0)

    def test_weighted_moving_average_prefers_newer_and_expires(self) -> None:
        wma = m.WeightedMovingAverage(window_seconds=10.0)
        wma.add(0.0, timestamp=0.0)
        val, count = wma.add(100.0, timestamp=5.0)
        self.assertEqual(count, 2)
        # Newer sample has weight 1.0, older has weight 0.5 -> ~66.7
        self.assertGreater(val, 60.0)
        # After old sample expires at t=11.0, only the newer sample remains
        val2, count2 = wma.value(11.0)
        self.assertEqual(count2, 1)
        self.assertAlmostEqual(val2, 100.0)


class TestProtectionMonitor(unittest.TestCase):
    def test_recovery_and_duplicate_seq(self) -> None:
        mon = m.ProtectionMonitor(stale_timeout=5.0, slow_threshold=4.0, recovery_samples=3)
        mon.mark_connected()
        ok1, _ = mon.evaluate_frame(m.SensorFrame(10.0, 1, 100.0))
        self.assertFalse(ok1)
        ok_dup, reason_dup = mon.evaluate_frame(m.SensorFrame(10.0, 1, 100.5))
        self.assertFalse(ok_dup)
        self.assertEqual(reason_dup, "duplicate_seq")
        ok2, _ = mon.evaluate_frame(m.SensorFrame(10.0, 2, 100.5))
        self.assertFalse(ok2)
        ok3, reason3 = mon.evaluate_frame(m.SensorFrame(10.0, 3, 101.0))
        self.assertTrue(ok3)
        self.assertEqual(reason3, "ok")

    def test_stale_and_slow_detection(self) -> None:
        mon = m.ProtectionMonitor(stale_timeout=5.0, slow_threshold=2.0, recovery_samples=1)
        mon.mark_connected()
        ok, _ = mon.evaluate_frame(m.SensorFrame(10.0, 1, 10.0))
        self.assertTrue(ok)
        self.assertFalse(mon.check_stale(14.0))
        self.assertTrue(mon.check_stale(16.0))
        self.assertFalse(mon.needs_force_reconnect(19.0))
        self.assertTrue(mon.needs_force_reconnect(21.0))

        ok_slow, reason = mon.evaluate_frame(m.SensorFrame(10.0, 2, 19.0))
        self.assertFalse(ok_slow)
        self.assertTrue(reason.startswith("slow"))


class TestContentSkew(unittest.TestCase):
    def test_dark_screen_has_no_skew(self) -> None:
        skew, score = m.compute_content_skew(
            ambient_target=50,
            sample={"luma_mean": 0.02, "luma_p90": 0.03},
            content_ref=0.05,
            max_skew=25.0,
        )
        self.assertEqual(skew, 0)
        self.assertLess(score, 0.05)

    def test_bright_screen_dim_room_stronger_than_bright_room(self) -> None:
        bright = {"luma_mean": 0.9, "luma_p90": 1.0}
        skew_dim, _ = m.compute_content_skew(45, bright, content_ref=0.05, max_skew=25.0)
        skew_day, _ = m.compute_content_skew(95, bright, content_ref=0.05, max_skew=25.0)
        self.assertLess(skew_dim, 0)
        self.assertLess(skew_day, 0)
        self.assertLess(skew_dim, skew_day)
        self.assertGreaterEqual(skew_dim, -25)


class TestDDCQuarantine(unittest.TestCase):
    def test_timeout_immediately_quarantines_only_bad_bus(self) -> None:
        w = m.AsyncDDCWriter([], [], dry_run=False, ddc_timeout=5.0, slow_threshold_s=1.0, max_strikes=3)
        any_ok = w._record_results({
            "bus=1": (False, 5.01, "timeout"),
            "bus=2": (True, 0.07, ""),
        })
        self.assertTrue(any_ok)
        self.assertIn("bus=1", w.quarantined)
        self.assertNotIn("bus=2", w.quarantined)

    def test_slow_strikes_reset_on_fast_write_then_quarantine(self) -> None:
        w = m.AsyncDDCWriter([], [], dry_run=False, ddc_timeout=5.0, slow_threshold_s=1.0, max_strikes=3)
        w._record_results({"bus=3": (True, 1.5, "")})
        w._record_results({"bus=3": (True, 1.5, "")})
        self.assertNotIn("bus=3", w.quarantined)
        w._record_results({"bus=3": (True, 0.08, "")})
        w._record_results({"bus=3": (True, 1.5, "")})
        w._record_results({"bus=3": (True, 1.5, "")})
        self.assertNotIn("bus=3", w.quarantined)
        w._record_results({"bus=3": (True, 1.5, "")})
        self.assertIn("bus=3", w.quarantined)

    def test_error_strikes_and_persistence_across_refresh(self) -> None:
        w = m.AsyncDDCWriter([], [], dry_run=False, ddc_timeout=5.0, slow_threshold_s=1.0, max_strikes=3)
        for _ in range(3):
            w._record_results({"bus=4": (False, 0.1, "i2c error")})
        self.assertIn("bus=4", w.quarantined)

        orig = m.detect_ddc_buses
        try:
            m.detect_ddc_buses = lambda timeout_s=10.0: [2, 4]
            w.invalidate_buses("test hotplug")
            w._refresh_buses()
        finally:
            m.detect_ddc_buses = orig
        self.assertIn("bus=4", w.quarantined)
        self.assertNotIn("bus=2", w.quarantined)


if __name__ == "__main__":
    unittest.main()
