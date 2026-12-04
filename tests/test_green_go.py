"""Automated unit, property-fuzzing, config, security, and HUD server tests."""
from __future__ import annotations

import io
import json
import pathlib
import re
import sys
import tempfile
import threading
import time
import types
import unittest
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer
from unittest import mock

import cv2
import numpy as np
from hypothesis import given, settings
from hypothesis import strategies as st

REPO_ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT / "pi"))

import green_go  # noqa: E402
import robot.hud as hud_mod  # noqa: E402
import robot.main as main_mod  # noqa: E402
import robot.serial_link as serial_link  # noqa: E402
from robot.config import RobotConfig, load_config, validate_camera_source, validate_serial_port  # noqa: E402
from robot.control import PidController  # noqa: E402
from robot.hud import STATE, HudHandler, render_hud_jpeg  # noqa: E402
from robot.main import Cam, main, run_loop  # noqa: E402
from robot.vision import VisionTracker, band_cx  # noqa: E402


def make_tape_frame(tape_cx: int | None = None, bg: int = 235) -> np.ndarray:
    """Build a synthetic 320x240 BGR frame with optional vertical green tape."""
    frame = np.full((green_go.H, green_go.W, 3), bg, dtype=np.uint8)
    if tape_cx is not None:
        x0 = max(0, int(tape_cx - 14))
        x1 = min(green_go.W, int(tape_cx + 15))
        frame[:, x0:x1] = (40, 200, 40)
    return frame


def _dispatch_hud_request(path: str, headers: dict[str, str] | None = None) -> tuple[int, dict[str, str], bytes]:
    """Exercise HudHandler.do_GET in-process without requiring OS loopback sockets."""
    raw_headers = "\r\n".join(f"{k}: {v}" for k, v in (headers or {}).items())
    req_bytes = f"GET {path} HTTP/1.1\r\nHost: 127.0.0.1\r\n{raw_headers}\r\n\r\n".encode("ascii")
    rfile = io.BytesIO(req_bytes)
    wfile = io.BytesIO()

    class _MockSock:
        def settimeout(self, _timeout: float) -> None:
            pass

        def makefile(self, mode: str, *_args: object, **_kwargs: object) -> io.BytesIO:
            return rfile if "r" in mode else wfile

        def sendall(self, data: bytes) -> None:
            wfile.write(data)

    HudHandler(_MockSock(), ("127.0.0.1", 54321), mock.MagicMock())
    raw_resp = wfile.getvalue()
    head_raw, _, body = raw_resp.partition(b"\r\n\r\n")
    lines = head_raw.decode("iso-8859-1").split("\r\n")
    status_code = int(lines[0].split()[1])
    resp_headers: dict[str, str] = {}
    for line in lines[1:]:
        if ":" in line:
            k, v = line.split(":", 1)
            resp_headers[k.strip()] = v.strip()
    return status_code, resp_headers, body


class VisionAndControlTests(unittest.TestCase):
    def test_config_validation_and_cli_validators(self) -> None:
        cfg = load_config()
        assert cfg.web_host == "127.0.0.1"
        assert cfg.max_pwm == 175

        invalid_configs = [
            {"width": 10},
            {"cmd_ms": 999},
            {"far_top": 200, "far_bot": 100},
            {"min_pwm": 200, "max_pwm": 150},
            {"web_port": 70000},
            {"green_lo": (100, 50, 50), "green_hi": (80, 255, 255)},
            {"green_lo": (35, 200, 45), "green_hi": (95, 100, 255)},
            {"in_tol_px": 40.0, "out_tol_px": 30.0},
            {"min_pixels": 0},
            {"settle_s": -0.1},
            {"line_loss_grace_frames": -1},
        ]
        for kwargs in invalid_configs:
            with self.assertRaises(ValueError):
                RobotConfig(**kwargs)  # type: ignore[arg-type]

        with tempfile.TemporaryDirectory() as tmpdir:
            bad_root = pathlib.Path(tmpdir) / "bad_root.json"
            bad_root.write_text("[1, 2, 3]", encoding="utf-8")
            with self.assertRaises(ValueError):
                load_config(bad_root)

            bad_pid = pathlib.Path(tmpdir) / "bad_pid.json"
            bad_pid.write_text('{"pid": "invalid"}', encoding="utf-8")
            with self.assertRaises(ValueError):
                load_config(bad_pid)

            bad_hsv = pathlib.Path(tmpdir) / "bad_hsv.json"
            bad_hsv.write_text('{"green_lo": [35, 55]}', encoding="utf-8")
            with self.assertRaises(ValueError):
                load_config(bad_hsv)

        assert validate_camera_source("0") == 0
        assert validate_camera_source("/dev/video0") == "/dev/video0"
        assert validate_camera_source("/dev/v4l/by-id/cam0") == "/dev/v4l/by-id/cam0"
        assert validate_camera_source("http://127.0.0.1:8080/mjpg") == "http://127.0.0.1:8080/mjpg"
        assert validate_camera_source("sample.mp4") == "sample.mp4"
        for bad_cam in (
            "",
            "99",
            "../evil.avi",
            "http://evil.example/cam",
            "http://127.0.0.1.evil.com/cam",
            "https://localhost/cam",
        ):
            with self.assertRaises(ValueError):
                validate_camera_source(bad_cam)

        assert validate_serial_port("auto") == "auto"
        assert validate_serial_port("/dev/ttyACM0") == "/dev/ttyACM0"
        assert validate_serial_port("COM3") == "COM3"
        assert validate_serial_port("/dev/pts/4") == "/dev/pts/4"
        for bad_port in ("", "/etc/passwd", "COM1;rm -rf"):
            with self.assertRaises(ValueError):
                validate_serial_port(bad_port)

    def test_clamp_and_ramp_pwm(self) -> None:
        assert green_go.clamp_pwm(0) == 0
        assert green_go.clamp_pwm(45) == green_go.MIN_PWM
        assert green_go.clamp_pwm(-45) == -green_go.MIN_PWM
        assert green_go.clamp_pwm(160) == 160
        assert green_go.clamp_pwm(999) == green_go.MAX_PWM
        assert green_go.clamp_pwm(-999) == -green_go.MAX_PWM

        assert green_go.ramp_pwm(150, -150) == 0
        assert green_go.ramp_pwm(0, 170) == green_go.MIN_PWM
        assert green_go.ramp_pwm(130, 175, max_step=25) == 155
        assert green_go.ramp_pwm(175, 130, max_step=20) == 155
        assert green_go.ramp_pwm(150, 0) == 0

    def test_pid_controller_and_anti_windup(self) -> None:
        pid = green_go.PidController(kp=0.3, ki=0.1, kd=0.1, integral_limit=10.0)
        out1 = pid.update(20.0, dt=0.1)
        self.assertAlmostEqual(out1, 0.3 * 20.0 + 0.1 * 2.0, places=3)
        for _ in range(50):
            pid.update(50.0, dt=0.1)
        assert pid.integral <= 10.0
        pid.reset()
        assert pid.integral == 0.0
        assert pid.prev_err is None

    def test_find_tape_blank_aligned_shifted_and_lighting(self) -> None:
        found_blank, err_blank, _ = green_go.find_tape(make_tape_frame(None))
        assert not found_blank
        assert err_blank == 0.0

        for bg in (120, 235):
            found_c, err_c, _, conf = green_go.find_tape_detailed(make_tape_frame(green_go.W // 2, bg=bg))
            assert found_c
            assert abs(err_c) < 2.0
            assert conf > 0.8

        found_right, err_right, _ = green_go.find_tape(make_tape_frame(green_go.W // 2 + 75))
        assert found_right
        assert err_right > 65.0

        found_left, err_left, _ = green_go.find_tape(make_tape_frame(green_go.W // 2 - 75))
        assert found_left
        assert err_left < -65.0

    def test_find_tape_ignores_stray_reflection_and_handles_edge_shapes(self) -> None:
        frame = make_tape_frame(green_go.W // 2)
        frame[green_go.NEAR_TOP + 10 : green_go.NEAR_TOP + 22, 298:312] = (40, 200, 40)
        found, err, _ = green_go.find_tape(frame)
        assert found
        assert abs(err) < 3.0

        # Non-320x240 frame triggers resize path
        large = np.full((480, 640, 3), 235, dtype=np.uint8)
        large[:, 300:340] = (40, 200, 40)
        found_lg, err_lg, _, _ = green_go.find_tape_detailed(large)
        assert found_lg
        assert abs(err_lg) < 3.0

        # Far-band only detection (near band blank)
        far_only = make_tape_frame(None)
        cx = green_go.W // 2 - 35
        far_only[green_go.FAR_TOP : green_go.FAR_BOT, cx - 14 : cx + 15] = (40, 200, 40)
        found_far, err_far, _, conf_far = green_go.find_tape_detailed(far_only)
        assert found_far
        self.assertAlmostEqual(err_far, -35.0, delta=1.5)
        assert conf_far <= 0.7

        # Many tiny isolated green speckles >= min_pixels overall but < band_min_area per component
        speck = make_tape_frame(None)
        for y in range(green_go.FAR_TOP, green_go.NEAR_BOT, 12):
            for x in range(10, green_go.W - 10, 20):
                speck[y : y + 4, x : x + 4] = (40, 200, 40)
        found_sp, _, _ = green_go.find_tape(speck)
        assert not found_sp

        # Empty band_cx fallback
        zero_mask = np.zeros((100, 320), dtype=np.uint8)
        assert band_cx(zero_mask, 0, 50, min_area=1) == (None, 0)
        with mock.patch("robot.vision.cv2.connectedComponentsWithStats", return_value=(1, None, None, None)):
            tiny_mask = np.ones((20, 20), dtype=np.uint8) * 255
            assert band_cx(tiny_mask, 0, 20, min_area=1) == (None, 0)

    def test_find_tape_partial_band_and_dummy_uno(self) -> None:
        frame = make_tape_frame(None)
        cx = green_go.W // 2 + 40
        frame[green_go.NEAR_TOP : green_go.NEAR_BOT, cx - 14 : cx + 15] = (40, 200, 40)
        found, err, _, conf = green_go.find_tape_detailed(frame)
        assert found
        self.assertAlmostEqual(err, 40.0, delta=1.5)
        assert conf <= 0.7

        dummy = green_go.DummyUno()
        assert dummy.dist == 200
        assert dummy.fault_state == "OK"
        dummy.move(150, 150, 200)
        dummy.stop()
        dummy.poll()
        dummy.estop()
        assert dummy.fault_state == "FAULT_ESTOP"
        assert dummy.reset_fault()
        dummy.close()

    def test_find_tape_none_or_empty_and_step_fsm_transitions(self) -> None:
        found_none, err_none, mask_none = green_go.find_tape(None)
        assert not found_none
        assert err_none == 0.0
        assert mask_none is None

        mode, act, status, _ = green_go.step_fsm("GO", 1, 0.0, 0.0)
        assert (mode, act, status) == ("GO", ("STOP",), "NO GREEN - STOPPED")

        mode, act, status, slp = green_go.step_fsm("GO", 2, 10.0, 0.0)
        assert mode == "GO"
        assert act is not None and act[0] == "MOVE"
        assert "ON TAPE - FORWARD" in status
        assert slp == 0.0

        mode, act, status, _ = green_go.step_fsm("GO", 3, 45.0, 0.0)
        assert (mode, act) == ("RECENTRE", ("STOP",))
        assert "OFF CENTRE" in status

        mode, act, status, slp = green_go.step_fsm("RECENTRE", 3, 45.0, 1.0)
        assert mode == "RECENTRE"
        assert act == ("MOVE", green_go.PIVOT_PWM, -green_go.PIVOT_PWM, 71)
        assert "NUDGE" in status
        assert slp > 0.35

        mode, act, status, _ = green_go.step_fsm("RECENTRE", 3, -45.0, 1.0)
        assert "left" in status
        assert act == ("MOVE", -green_go.PIVOT_PWM, green_go.PIVOT_PWM, 71)

        mode, act, status, _ = green_go.step_fsm("RECENTRE", 3, 10.0, 1.5)
        assert (mode, act) == ("GO", None)
        assert "CENTRED" in status

        mode, act, status, _ = green_go.step_fsm("RECENTRE", 3, 45.0, 13.0)
        assert (mode, act, status) == ("RECENTRE", ("STOP",), "CANNOT RECENTRE - STOPPED")

    def test_hud_rendering_and_inprocess_handler(self) -> None:
        # None frame & imencode failure & cache hit
        assert render_hud_jpeg({"frame": None, "mask": None, "err": 0.0, "confidence": 0.0,
                                "status": "s", "dist": -1, "fault": "OK", "pwm_l": 0, "pwm_r": 0,
                                "connected": False}) is None

        frame = make_tape_frame(green_go.W // 2)
        found, err, mask, conf = green_go.find_tape_detailed(frame)
        assert found

        STATE.update(
            {
                "frame": frame,
                "mask": mask,
                "err": err,
                "confidence": conf,
                "status": "ON TAPE - FORWARD error=+0",
                "dist": 85,
                "fault": "OK",
                "pwm_l": 150,
                "pwm_r": 150,
                "connected": True,
            }
        )
        jpg = green_go.render()
        assert jpg is not None and jpg.startswith(b"\xff\xd8")
        cached = render_hud_jpeg(STATE, min_interval_s=60.0)
        assert cached == jpg

        with mock.patch("robot.hud.cv2.imencode", return_value=(False, np.empty(0, dtype=np.uint8))):
            assert render_hud_jpeg(STATE, min_interval_s=0.0) is None

        test_tok = "secret123"
        HudHandler.auth_token = test_tok
        HudHandler._ip_conns.clear()
        HudHandler._active_streams = 0
        try:
            code, hdrs, body = _dispatch_hud_request("/status.json")
            assert code == 401
            assert body == b"Unauthorized"
            assert "style-src 'self'" in hdrs["Content-Security-Policy"]
            assert "'unsafe-inline'" not in hdrs["Content-Security-Policy"]

            code, hdrs, body = _dispatch_hud_request("/status.json", {"Authorization": f"Bearer {test_tok}"})
            assert code == 200
            assert hdrs["X-Content-Type-Options"] == "nosniff"
            assert hdrs["X-Frame-Options"] == "DENY"
            assert json.loads(body.decode("utf-8"))["dist_cm"] == 85

            code, _, body = _dispatch_hud_request(f"/?token={test_tok}")
            assert code == 200 and b"/styles.css" in body and b"/stream" in body

            code, hdrs, body = _dispatch_hud_request(f"/styles.css?token={test_tok}")
            assert code == 200 and "text/css" in hdrs["Content-Type"] and b"background" in body

            code, _, _ = _dispatch_hud_request(f"/unknown?token={test_tok}")
            assert code == 404

            HudHandler._ip_conns["127.0.0.1"] = 99
            code, _, _ = _dispatch_hud_request(f"/status.json?token={test_tok}")
            assert code == 429
            HudHandler._ip_conns.clear()

            # Stream capacity limit (503) and BrokenPipeError handling
            HudHandler._active_streams = HudHandler.max_active_streams
            code, _, _ = _dispatch_hud_request(f"/stream?token={test_tok}")
            assert code == 503
            HudHandler._active_streams = 0

            with mock.patch.object(hud_mod.time, "sleep", side_effect=BrokenPipeError("closed")):
                code, hdrs, body = _dispatch_hud_request(f"/stream?token={test_tok}")
                assert code == 200
                assert b"Content-Type: image/jpeg" in body
                assert HudHandler._active_streams == 0
        finally:
            HudHandler._ip_conns.clear()
            HudHandler._active_streams = 0
            HudHandler.auth_token = None

    def test_render_mjpeg_status_auth_ratelimit_and_404(self) -> None:
        frame = make_tape_frame(green_go.W // 2)
        found, err, mask, conf = green_go.find_tape_detailed(frame)
        assert found
        STATE.update(
            {
                "frame": frame,
                "mask": mask,
                "err": err,
                "confidence": conf,
                "status": "ON TAPE - FORWARD error=+0",
                "dist": 85,
                "fault": "OK",
                "pwm_l": 150,
                "pwm_r": 150,
                "connected": True,
            }
        )
        test_tok = "secret123"
        HudHandler.auth_token = test_tok
        HudHandler._ip_conns.clear()
        ThreadingHTTPServer.daemon_threads = True
        srv = ThreadingHTTPServer(("127.0.0.1", 0), HudHandler)
        port = srv.server_address[1]
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        try:
            try:
                with self.assertRaises(urllib.error.HTTPError) as unauth:
                    urllib.request.urlopen(f"http://127.0.0.1:{port}/status.json", timeout=3)
                assert unauth.exception.code == 401
            except urllib.error.URLError as exc:
                if isinstance(exc.reason, PermissionError):
                    self.skipTest("Loopback client sockets blocked by OS sandbox")
                raise

            req = urllib.request.Request(
                f"http://127.0.0.1:{port}/status.json",
                headers={"Authorization": f"Bearer {test_tok}"},
            )
            with urllib.request.urlopen(req, timeout=3) as resp:
                assert resp.status == 200
                data = json.loads(resp.read().decode("utf-8"))
                assert data["dist_cm"] == 85

            with urllib.request.urlopen(f"http://127.0.0.1:{port}/stream?token={test_tok}", timeout=3) as resp:
                chunk = resp.read(4096)
                assert b"Content-Type: image/jpeg" in chunk
                assert b"\xff\xd8" in chunk
        finally:
            HudHandler._ip_conns.clear()
            HudHandler.auth_token = None
            srv.shutdown()
            srv.server_close()

    def test_uno_serial_protocol_faults_and_disconnect(self) -> None:
        # Missing pyserial or missing Arduino port exits cleanly
        with mock.patch.object(serial_link, "serial", None), self.assertRaises(SystemExit):
            green_go.Uno(port="/dev/ttyACM0")

        fake_ser = mock.MagicMock()
        fake_ser.readline.side_effect = [b"PONG\n", b"OK,RESET\n", b"ERR,RESET_BLOCKED\n"]
        fake_ser.in_waiting = 32
        fake_ser.read.side_effect = [
            b"D,14,FAULT_",
            b"OBSTACLE\r\n",
            b"",
            OSError("USB read error"),
        ]
        fake_serial_mod = types.SimpleNamespace(Serial=mock.MagicMock(return_value=fake_ser))

        with (
            mock.patch.object(serial_link, "serial", fake_serial_mod),
            mock.patch.object(serial_link.time, "sleep", return_value=None),
        ):
            with (
                mock.patch.object(serial_link.pathlib.Path, "glob", return_value=[]),
                self.assertRaises(SystemExit),
            ):
                green_go.Uno(port="auto")

            uno = green_go.Uno(port="/dev/ttyACM0")
            fake_ser.write.assert_any_call(b"P\n")
            uno.move(40, 260, 150)
            fake_ser.write.assert_any_call(b"M,130,175,150\n")

            # Chunked serial poll across two reads
            uno.poll()
            assert uno.fault_state == "OK"
            uno.poll()
            assert uno.dist == 14
            assert uno.fault_state == "FAULT_OBSTACLE"

            # Empty read returns cleanly
            uno.poll()
            assert uno.reset_fault()
            assert uno.fault_state == "OK"
            assert not uno.reset_fault()

            uno.estop()
            assert uno.fault_state == "FAULT_ESTOP"

            # Read OSError triggers SERIAL_DISCONNECTED
            uno.poll()
            assert not uno.connected
            assert uno.fault_state == "SERIAL_DISCONNECTED"

            # Subsequent estop/reset_fault/poll while disconnected must not overwrite SERIAL_DISCONNECTED
            uno.estop()
            assert uno.fault_state == "SERIAL_DISCONNECTED"
            assert not uno.reset_fault()
            uno.poll()

            # Re-enable connected to test write/close OSError paths
            uno.connected = True
            fake_ser.write.side_effect = OSError("USB disconnected")
            fake_ser.close.side_effect = OSError("Already closed")
            uno.poll()
            assert not uno.connected
            uno.connected = True
            uno.close()

            # reset_fault OSError on readline
            uno2_ser = mock.MagicMock()
            uno2_ser.readline.side_effect = [b"UNEXPECTED\n", OSError("Read timeout")]
            fake_serial_mod.Serial.return_value = uno2_ser
            uno2 = green_go.Uno(port="/dev/ttyACM0")
            assert not uno2.reset_fault()
            assert not uno2.connected

        # parse_uno_line boundary cases
        assert green_go.parse_uno_line("D,999,OK") == (None, None)
        assert green_go.parse_uno_line("D,-5,OK") == (None, None)
        assert green_go.parse_uno_line("ERR,LATCHED,FAULT_SENSOR") == (None, "FAULT_SENSOR")
        assert green_go.parse_uno_line("X" * 70) == (None, None)

    def test_parse_args_cam_and_main_lifecycle(self) -> None:
        args = green_go.parse_args(["--dry-run", "--web", "9090", "--hud-token", "abc"])
        assert args.dry_run
        assert args.web == 9090
        assert args.token == "abc"

        with self.assertRaises(SystemExit):
            green_go.parse_args(["--web", "99999"])

        with mock.patch("robot.main.cv2.VideoCapture") as mock_cap:
            mock_cap.return_value.isOpened.return_value = False
            with self.assertRaises(SystemExit):
                Cam(0)

        with tempfile.TemporaryDirectory() as tmpdir:
            vid_path = pathlib.Path(tmpdir) / "test.avi"
            fourcc = cv2.VideoWriter_fourcc(*"MJPG")  # type: ignore[attr-defined]
            writer = cv2.VideoWriter(str(vid_path), fourcc, 15.0, (green_go.W, green_go.H))
            assert writer.isOpened()
            for _ in range(10):
                writer.write(make_tape_frame(green_go.W // 2))
            writer.release()

            cam = Cam(str(vid_path))
            try:
                frame = None
                for _ in range(40):
                    frame, _ = cam.read()
                    if frame is not None:
                        break
                    time.sleep(0.02)
                assert frame is not None
                found, err, _ = green_go.find_tape(frame)
                assert found and abs(err) < 2.0
            finally:
                cam.close()

        # main() invalid camera exit & Cam SystemExit cleanup & normal KeyboardInterrupt shutdown
        with self.assertRaises(SystemExit):
            main(["--dry-run", "--camera", "http://evil.example/stream"])

        fake_uno = mock.MagicMock()
        with (
            mock.patch.object(main_mod, "DummyUno", return_value=fake_uno),
            mock.patch.object(main_mod, "Cam", side_effect=SystemExit("Camera not found.")),
            self.assertRaises(SystemExit),
        ):
            main(["--dry-run"])
        fake_uno.close.assert_called_once()

        fake_cam = mock.MagicMock()
        fake_srv = mock.MagicMock()
        with (
            mock.patch.object(main_mod, "DummyUno", return_value=fake_uno),
            mock.patch.object(main_mod, "Cam", return_value=fake_cam),
            mock.patch.object(main_mod, "start_hud_server", return_value=fake_srv),
            mock.patch.object(main_mod, "run_loop", side_effect=KeyboardInterrupt),
        ):
            fake_uno.reset_mock()
            main(["--dry-run"])
        fake_srv.shutdown.assert_called_once()
        fake_srv.server_close.assert_called_once()
        fake_uno.close.assert_called_once()
        fake_cam.close.assert_called_once()

    def test_controller_run_loop_branches(self) -> None:
        cfg = RobotConfig(settle_s=0.0, line_loss_grace_frames=1)
        pid = PidController(cfg.pid.kp, cfg.pid.ki, cfg.pid.kd, cfg.pid.integral_limit)
        tracker = VisionTracker(cfg)

        f_center = make_tape_frame(cfg.width // 2)
        f_right = make_tape_frame(cfg.width // 2 + 75)
        f_blank = make_tape_frame(None)

        class FakeCam:
            def __init__(self) -> None:
                self.idx = 0
                self.seq: list[tuple[np.ndarray | None, float]] = [
                    (None, 0.0),         # NO FRAME
                    (f_center, 100.0),   # green_count=1 -> NO GREEN
                    (f_center, 100.03),  # green_count=2 -> ON TAPE FORWARD
                    (f_center, 100.03),  # duplicate stamp -> sleep(0.005)
                    (f_blank, 100.06),   # miss_streak=1 -> LINE GAP HOLD
                    (f_blank, 100.09),   # miss_streak=2 -> NO GREEN - STOPPED
                    (f_center, 100.12),  # green_count=1
                    (f_center, 100.15),  # green_count=2 -> ON TAPE FORWARD
                    (f_right, 100.18),   # OFF CENTRE -> RECENTRE
                    (f_right, 100.21),   # NUDGE
                    (f_center, 100.24),  # CENTRED - RESUMING
                    (f_center, 100.27),  # OBSTACLE (dist=10)
                    (f_center, 100.30),  # SENSOR FAULT (dist=-1)
                    (f_center, 100.33),  # ARDUINO FAULT_OBSTACLE
                    (f_center, 100.36),  # SERIAL DISCONNECTED
                ]

            def read(self) -> tuple[np.ndarray | None, float]:
                if self.idx >= len(self.seq):
                    return self.seq[-1]
                item = self.seq[self.idx]
                self.idx += 1
                return item

        class FakeUno:
            def __init__(self) -> None:
                self.dist = 85
                self.fault_state = "OK"
                self.connected = True
                self.stops = 0
                self.moves: list[tuple[float, float, int | None]] = []
                self.polls = 0

            def poll(self) -> None:
                self.polls += 1

            def stop(self) -> None:
                self.stops += 1

            def move(self, left: float, right: float, ms: int | None = None) -> None:
                self.moves.append((left, right, ms))

        cam = FakeCam()
        uno = FakeUno()

        with (
            mock.patch("robot.main.time.sleep", return_value=None),
            mock.patch("robot.main.time.time", side_effect=[100.0 + i * 0.03 for i in range(40)]),
        ):
            run_loop(cam, uno, tracker, pid, cfg, max_iterations=11)
            assert len(uno.moves) >= 2
            assert uno.stops >= 3

            uno.dist = 10
            run_loop(cam, uno, tracker, pid, cfg, max_iterations=1)
            assert "OBSTACLE" in STATE["status"]

            uno.dist = -1
            run_loop(cam, uno, tracker, pid, cfg, max_iterations=1)
            assert "SENSOR FAULT" in STATE["status"]

            uno.dist = 85
            uno.fault_state = "FAULT_OBSTACLE"
            run_loop(cam, uno, tracker, pid, cfg, max_iterations=1)
            assert "FAULT_OBSTACLE" in STATE["status"]

            uno.connected = False
            run_loop(cam, uno, tracker, pid, cfg, max_iterations=1)
            assert "SERIAL DISCONNECTED" in STATE["status"]

    def test_web_security_accessibility_and_links(self) -> None:
        html = (REPO_ROOT / "web" / "index.html").read_text(encoding="utf-8")
        nginx = (REPO_ROOT / "web" / "nginx.conf").read_text(encoding="utf-8")
        vercel = json.loads((REPO_ROOT / "vercel.json").read_text(encoding="utf-8"))

        assert "style=" not in html
        assert "priyanrajj-hub/VIT---CLASH-OF-COMMITS---META-MONKEY" not in html
        for btn_match in re.finditer(r"<button\b[^>]*>", html):
            assert 'type="button"' in btn_match.group(0)

        for attr_match in re.finditer(r'(?:src|href|poster)="([^"]+)"', html):
            target = attr_match.group(1)
            if target.startswith(("http://", "https://", "#", "data:")):
                continue
            assert (REPO_ROOT / "web" / target).exists(), f"Missing web asset: {target}"

        csp_vercel = next(
            h["value"] for h in vercel["headers"][0]["headers"] if h["key"] == "Content-Security-Policy"
        )
        assert "'unsafe-inline'" not in csp_vercel
        assert "style-src 'self'" in csp_vercel
        assert "'unsafe-inline'" not in nginx
        assert nginx.count("Content-Security-Policy") >= 2


class PropertyFuzzTests(unittest.TestCase):
    @given(st.text(max_size=120))
    @settings(max_examples=80)
    def test_fuzz_parse_uno_line_never_crashes(self, text: str) -> None:
        dist_val, state_val = green_go.parse_uno_line(text)
        if dist_val is not None:
            assert -1 <= dist_val <= 400
        if state_val is not None:
            assert 2 <= len(state_val) <= 24

    @given(st.integers(-1000, 1000), st.integers(-1000, 1000))
    @settings(max_examples=80)
    def test_fuzz_clamp_and_ramp_invariants(self, prev: int, target: int) -> None:
        c = green_go.clamp_pwm(target)
        assert abs(c) <= green_go.MAX_PWM
        if c != 0:
            assert abs(c) >= green_go.MIN_PWM
        r = green_go.ramp_pwm(prev, target)
        assert abs(r) <= green_go.MAX_PWM
        if prev != 0 and target != 0 and (prev > 0) != (target > 0):
            assert r == 0


if __name__ == "__main__":
    unittest.main()
