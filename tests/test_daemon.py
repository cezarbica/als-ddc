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

    def test_auto_detect_default_fallback_is_not_quarantined(self) -> None:
        w = m.AsyncDDCWriter([], [], dry_run=False, ddc_timeout=5.0, slow_threshold_s=1.0, max_strikes=3)
        for _ in range(5):
            self.assertFalse(w._record_results({"default": (False, 0.05, "EACCES")}))
        for _ in range(5):
            self.assertTrue(w._record_results({"default": (True, 1.8, "")}))
        self.assertNotIn("default", w.quarantined)

        # Explicit target mode still quarantines "default" normally
        w_explicit = m.AsyncDDCWriter(["1"], [], dry_run=False, ddc_timeout=5.0, slow_threshold_s=1.0, max_strikes=3)
        for _ in range(3):
            w_explicit._record_results({"default": (True, 1.8, "")})
        self.assertIn("default", w_explicit.quarantined)


class TestBootResilience(unittest.TestCase):
    def test_writer_refreshes_buses_after_default_fallback_write(self) -> None:
        w = m.AsyncDDCWriter([], [], dry_run=False, ddc_timeout=5.0, min_interval_s=0.0, slow_threshold_s=1.0, max_strikes=3)
        calls: list[list[int]] = []
        detect_calls = 0

        def fake_detect(timeout_s: float = 10.0) -> list[int]:
            nonlocal detect_calls
            detect_calls += 1
            return [] if detect_calls == 1 else [2]

        def fake_set(brightness, displays, buses, dry_run, ddc_timeout, fast_mode=True, skip_targets=None):
            calls.append(list(buses))
            if not buses:
                return {"default": (True, 1.5, "")}
            return {f"bus={buses[0]}": (True, 0.07, "")}

        orig_detect = m.detect_ddc_buses
        orig_set = m.set_monitor_brightness_detailed
        try:
            m.detect_ddc_buses = fake_detect
            m.set_monitor_brightness_detailed = fake_set
            w.start()
            w.submit(50)
            import time
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline and w._last_applied != 50:
                time.sleep(0.01)
            self.assertEqual(calls[0], [])
            # Either still dirty (pending next cycle) or already refreshed to [2]
            self.assertTrue(w._buses_dirty or w._cached_buses == [2])

            w.submit(55)
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline and w._last_applied != 55:
                time.sleep(0.01)
            self.assertEqual(calls[1], [2])
            self.assertEqual(w._cached_buses, [2])
            self.assertNotIn("default", w.quarantined)
        finally:
            w.stop()
            m.detect_ddc_buses = orig_detect
            m.set_monitor_brightness_detailed = orig_set

    def test_lightmap_retries_transient_exit_and_stops_on_exit_2(self) -> None:
        import io
        import threading

        class FakeProc:
            def __init__(self, lines: list[str], rc: int) -> None:
                self.stdout = io.StringIO("".join(lines))
                self._rc = rc

            def poll(self):
                return self._rc

            def wait(self, timeout=None):
                return self._rc

            def terminate(self):
                pass

            def kill(self):
                pass

        # Case 1: transient exit 1 retries and recovers
        seq = [
            FakeProc([], rc=1),
            FakeProc(['{"connector":"HDMI-A-2","luma_mean":0.1,"luma_p90":0.2}\n'], rc=0),
        ]
        spawn_count = 0
        got_sample = threading.Event()

        def fake_popen(*args, **kwargs):
            nonlocal spawn_count
            p = seq[min(spawn_count, len(seq) - 1)]
            spawn_count += 1
            return p

        orig_popen = m.subprocess.Popen
        reader = m.AsyncLightmapReader("/bin/true", interval_spec="auto", on_update=got_sample.set, connector="HDMI-A-2")
        reader.available = True
        orig_wait = reader._stop.wait
        reader._stop.wait = lambda timeout=None: orig_wait(timeout=0.01 if spawn_count < 2 else timeout)
        try:
            m.subprocess.Popen = fake_popen
            t = threading.Thread(target=reader._run, daemon=True)
            t.start()
            self.assertTrue(got_sample.wait(timeout=2.0))
            self.assertGreaterEqual(spawn_count, 2)
            reader.stop()
            t.join(timeout=2.0)
        finally:
            m.subprocess.Popen = orig_popen

        # Case 2: exit code 2 (unsupported GPU) stops permanently without retrying
        spawn_count_2 = 0

        def fake_popen_2(*args, **kwargs):
            nonlocal spawn_count_2
            spawn_count_2 += 1
            return FakeProc([], rc=2)

        reader2 = m.AsyncLightmapReader("/bin/true", interval_spec="auto")
        reader2.available = True
        try:
            m.subprocess.Popen = fake_popen_2
            reader2._run()
        finally:
            m.subprocess.Popen = orig_popen
        self.assertEqual(spawn_count_2, 1)
        self.assertFalse(reader2.available)

    def test_service_unit_targets_graphical_session(self) -> None:
        svc_path = os.path.join(HOST_DIR, "als-ddc.service")
        with open(svc_path, encoding="utf-8") as f:
            text = f.read()
        self.assertIn("PartOf=graphical-session.target", text)
        self.assertIn("After=graphical-session.target", text)
        self.assertIn("WantedBy=graphical-session.target", text)

    def test_setup_cleans_stale_default_target_symlink_only_when_needed(self) -> None:
        import re
        import socket
        import stat
        import subprocess
        import tempfile

        build_deb = os.path.abspath(os.path.join(HOST_DIR, "..", "packaging", "build-deb.sh"))
        with open(build_deb, encoding="utf-8") as f:
            src = f.read()
        match = re.search(
            r'cat > "\$\{STAGE_DIR\}/usr/bin/als-ddc-setup" <<\'EOF\'\n(.*?)\nEOF',
            src,
            re.DOTALL,
        )
        self.assertIsNotNone(match, "Could not extract als-ddc-setup from build-deb.sh")
        setup_script = match.group(1)

        with tempfile.TemporaryDirectory() as tmp:
            setup_path = os.path.join(tmp, "als-ddc-setup")
            with open(setup_path, "w", encoding="utf-8") as f:
                f.write(setup_script)
            os.chmod(setup_path, os.stat(setup_path).st_mode | stat.S_IXUSR)

            bin_dir = os.path.join(tmp, "bin")
            os.makedirs(bin_dir)
            log_file = os.path.join(tmp, "systemctl.log")
            # Stub python3, arduino-cli, ddcutil, and systemctl
            stubs = {
                "python3": "#!/bin/sh\nexit 0\n",
                "arduino-cli": "#!/bin/sh\nexit 0\n",
                "ddcutil": "#!/bin/sh\nexit 0\n",
                "systemctl": f'#!/bin/sh\necho "$@" >> "{log_file}"\nexit 0\n',
            }
            for name, body in stubs.items():
                p = os.path.join(bin_dir, name)
                with open(p, "w", encoding="utf-8") as f:
                    f.write(body)
                os.chmod(p, 0o755)

            # Create a dummy Unix socket at $XDG_RUNTIME_DIR/bus
            rt_dir = os.path.join(tmp, "run")
            os.makedirs(rt_dir)
            sock_path = os.path.join(rt_dir, "bus")
            sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            sock.bind(sock_path)
            try:
                cfg_home = os.path.join(tmp, "config")
                stale_dir = os.path.join(cfg_home, "systemd", "user", "default.target.wants")
                os.makedirs(stale_dir)
                stale_link = os.path.join(stale_dir, "als-ddc.service")
                os.symlink("/usr/lib/systemd/user/als-ddc.service", stale_link)

                env = dict(os.environ)
                env.update({
                    "HOME": tmp,
                    "XDG_CONFIG_HOME": cfg_home,
                    "XDG_RUNTIME_DIR": rt_dir,
                    "PATH": f"{bin_dir}:{os.environ.get('PATH', '')}",
                })

                # Case 1: stale legacy symlink exists -> removed and logged
                res1 = subprocess.run([setup_path, "--skip-firmware"], env=env, text=True, capture_output=True)
                self.assertEqual(res1.returncode, 0, res1.stderr)
                self.assertFalse(os.path.lexists(stale_link))
                self.assertIn("Removing legacy symlink", res1.stdout)
                with open(log_file, encoding="utf-8") as f:
                    calls = f.read()
                self.assertIn("--user reenable als-ddc.service", calls)
                self.assertIn("--user restart als-ddc.service", calls)

                # Case 2: already clean -> no cleanup message, still succeeds
                os.remove(log_file)
                res2 = subprocess.run([setup_path, "--skip-firmware"], env=env, text=True, capture_output=True)
                self.assertEqual(res2.returncode, 0, res2.stderr)
                self.assertNotIn("Removing legacy symlink", res2.stdout)
                with open(log_file, encoding="utf-8") as f:
                    calls2 = f.read()
                self.assertIn("--user reenable als-ddc.service", calls2)
                self.assertIn("--user restart als-ddc.service", calls2)
            finally:
                sock.close()


if __name__ == "__main__":
    unittest.main()
