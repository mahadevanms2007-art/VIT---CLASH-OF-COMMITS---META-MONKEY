"""Main controller loop combining Cam, VisionTracker, PidController, Uno, and HudServer."""
from __future__ import annotations

import argparse
import logging
import os
import sys
import threading
import time
from collections.abc import Sequence
from dataclasses import dataclass
from typing import Any

import cv2
import numpy as np
from numpy.typing import NDArray

from robot.config import RobotConfig, load_config, validate_camera_source
from robot.control import PidController, ramp_pwm, step_fsm
from robot.hud import STATE, start_hud_server
from robot.serial_link import DummyUno, Uno
from robot.vision import VisionTracker

LOG = logging.getLogger("robot.main")


@dataclass
class _LoopState:
    mode: str = "GO"
    recentre_start: float = 0.0
    green_count: int = 0
    miss_streak: int = 0
    last_stamp: float = 0.0
    prev_l: int = 0
    prev_r: int = 0
    t_poll: float = 0.0
    t_print: float = 0.0
    last_tag: str = ""


class Cam:
    """Threaded OpenCV camera reader retaining only the newest frame."""

    def __init__(self, src: int | str, width: int = 320, height: int = 240) -> None:
        use_v4l2 = isinstance(src, int) and sys.platform.startswith("linux")
        self.cap = cv2.VideoCapture(src, cv2.CAP_V4L2) if use_v4l2 else cv2.VideoCapture(src)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))  # type: ignore[attr-defined]
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not self.cap.isOpened():
            sys.exit("Camera not found.")
        self.frame: NDArray[np.uint8] | None = None
        self.stamp: float = 0.0
        self.ok: bool = True
        self.lock = threading.Lock()
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self) -> None:
        while self.ok:
            ret, frame = self.cap.read()
            if ret and frame is not None:
                arr = np.asarray(frame, dtype=np.uint8)
                with self.lock:
                    self.frame, self.stamp = arr, time.time()
            else:
                time.sleep(0.05)

    def read(self) -> tuple[NDArray[np.uint8] | None, float]:
        """Return latest frame copy and capture timestamp, or (None, 0.0)."""
        with self.lock:
            if self.frame is None:
                return None, 0.0
            return self.frame.copy(), self.stamp

    def close(self) -> None:
        """Stop capture thread and release camera handle."""
        self.ok = False
        time.sleep(0.1)
        self.cap.release()


def parse_args(argv: Sequence[str] | None = None, default_cfg: RobotConfig | None = None) -> argparse.Namespace:
    """Parse and validate CLI arguments."""
    cfg = default_cfg or RobotConfig()
    ap = argparse.ArgumentParser(description="4WD Green Line Follower Robot controller")
    ap.add_argument("--config", default=None, help="Path to JSON config (default: pi/config.json)")
    ap.add_argument("--camera", default="0", help="Camera index or V4L2 device path (default: 0)")
    ap.add_argument("--port", default="auto", help="Arduino serial port or 'auto'")
    ap.add_argument("--host", default=cfg.web_host, help="HTTP HUD bind host (default: 127.0.0.1)")
    ap.add_argument("--web", type=int, default=cfg.web_port, help="MJPEG live-view HTTP port (default: 8080)")
    ap.add_argument(
        "--hud-token",
        "--token",
        dest="token",
        default=os.environ.get("HUD_TOKEN"),
        help="Optional Bearer/query auth token for HTTP HUD",
    )
    ap.add_argument("--dry-run", action="store_true", help="Run vision + live view without an Arduino connected")
    args = ap.parse_args(argv)
    if not (1 <= int(args.web) <= 65535):
        ap.error("--web must be between 1 and 65535")
    return args


def _reset_safety(loop_st: _LoopState, pid: PidController, uno: Any, send_stop: bool) -> None:
    if send_stop:
        uno.stop()
    loop_st.prev_l = 0
    loop_st.prev_r = 0
    loop_st.green_count = 0
    loop_st.mode = "GO"
    pid.reset()


def _check_safety_block(
    uno: Any,
    frame: NDArray[np.uint8] | None,
    stamp: float,
    now: float,
    cfg: RobotConfig,
) -> tuple[str, bool] | None:
    if not uno.connected:
        return "SERIAL DISCONNECTED - STOPPED", False
    if uno.fault_state != "OK":
        return f"ARDUINO {uno.fault_state} - LATCHED STOP", True
    if frame is None or now - stamp > cfg.frame_timeout_s:
        return "NO FRAME from camera - STOPPED", True
    if uno.dist < 0:
        return "SENSOR FAULT - STOPPED", True
    if uno.dist < cfg.stop_cm:
        return f"OBSTACLE {uno.dist} cm - STOPPED", True
    return None


def _record_status(loop_st: _LoopState, status: str, dist: int, now: float, force_log: bool = False) -> None:
    STATE["pwm_l"] = loop_st.prev_l
    STATE["pwm_r"] = loop_st.prev_r
    STATE["status"] = status
    tag = status.split(" error=")[0]
    if force_log or tag != loop_st.last_tag or now - loop_st.t_print > 0.3:
        LOG.info("%s  dist=%dcm", status, dist)
        loop_st.t_print = now
        loop_st.last_tag = tag


@dataclass(frozen=True)
class _ControlDeps:
    uno: Any
    tracker: VisionTracker
    pid: PidController
    cfg: RobotConfig


def _process_frame(
    frame: NDArray[np.uint8],
    stamp: float,
    now: float,
    loop_st: _LoopState,
    deps: _ControlDeps,
) -> tuple[str, float]:
    dt = 0.033 if loop_st.last_stamp == 0.0 else (stamp - loop_st.last_stamp)
    loop_st.last_stamp = stamp
    found, err, mask, conf = deps.tracker.detect(frame)
    STATE["mask"], STATE["err"], STATE["confidence"] = mask, err, conf

    if found:
        loop_st.green_count += 1
        loop_st.miss_streak = 0
    else:
        loop_st.miss_streak += 1
        if loop_st.green_count >= 2 and loop_st.miss_streak <= deps.cfg.line_loss_grace_frames:
            deps.uno.stop()
            loop_st.prev_l = loop_st.prev_r = 0
            return f"LINE GAP ({loop_st.miss_streak}/{deps.cfg.line_loss_grace_frames}) - HOLD", 0.0
        loop_st.green_count = 0

    prev_mode = loop_st.mode
    steer_corr = deps.pid.update(err, dt) if (loop_st.mode == "GO" and loop_st.green_count >= 2) else 0.0
    if loop_st.mode != "GO":
        deps.pid.reset()
    loop_st.mode, action, status, extra_sleep = step_fsm(
        loop_st.mode,
        loop_st.green_count,
        err,
        now - loop_st.recentre_start,
        steer_corr,
        cfg=deps.cfg,
    )
    if prev_mode == "GO" and loop_st.mode == "RECENTRE":
        loop_st.recentre_start = now
        deps.pid.reset()

    if action is not None:
        if action[0] == "STOP":
            deps.uno.stop()
            loop_st.prev_l = loop_st.prev_r = 0
        else:
            loop_st.prev_l = ramp_pwm(
                loop_st.prev_l, action[1], deps.cfg.max_pwm_step, deps.cfg.min_pwm, deps.cfg.max_pwm
            )
            loop_st.prev_r = ramp_pwm(
                loop_st.prev_r, action[2], deps.cfg.max_pwm_step, deps.cfg.min_pwm, deps.cfg.max_pwm
            )
            deps.uno.move(loop_st.prev_l, loop_st.prev_r, action[3])
    return status, extra_sleep


def run_loop(
    cam: Any,
    uno: Any,
    tracker: VisionTracker,
    pid: PidController,
    cfg: RobotConfig,
    max_iterations: int | None = None,
) -> None:
    """Run main vision-to-serial safety control loop (optionally bounded for tests)."""
    loop_st = _LoopState()
    deps = _ControlDeps(uno=uno, tracker=tracker, pid=pid, cfg=cfg)
    iters = 0
    while max_iterations is None or iters < max_iterations:
        iters += 1
        now = time.time()
        frame, stamp = cam.read()
        if now - loop_st.t_poll > 0.12:
            uno.poll()
            loop_st.t_poll = now
        if frame is not None:
            STATE["frame"] = frame
        STATE["dist"] = uno.dist
        STATE["fault"] = uno.fault_state
        STATE["connected"] = uno.connected

        safety = _check_safety_block(uno, frame, stamp, now, cfg)
        if safety is not None:
            status, should_stop = safety
            _reset_safety(loop_st, pid, uno, send_stop=should_stop)
            _record_status(loop_st, status, uno.dist, now)
            time.sleep(0.01)
            continue

        if stamp == loop_st.last_stamp or frame is None:
            time.sleep(0.005)
            continue

        status, extra_sleep = _process_frame(frame, stamp, now, loop_st, deps)
        _record_status(loop_st, status, uno.dist, now, force_log=extra_sleep > 0.0)
        time.sleep(extra_sleep if extra_sleep > 0.0 else 0.01)


def main(argv: Sequence[str] | None = None) -> None:
    """Run vision tracking, PID control loop, Arduino serial safety, and live HTTP HUD."""
    logging.basicConfig(level=logging.INFO, format="%(asctime)s [%(levelname)s] %(name)s: %(message)s")
    args = parse_args(argv)
    cfg = load_config(args.config)
    try:
        src = validate_camera_source(args.camera)
    except ValueError as exc:
        sys.exit(str(exc))

    pid = PidController(cfg.pid.kp, cfg.pid.ki, cfg.pid.kd, cfg.pid.integral_limit)
    tracker = VisionTracker(cfg)
    uno: Uno | DummyUno = DummyUno() if args.dry_run else Uno(args.port, cfg=cfg)
    try:
        cam = Cam(src, width=cfg.width, height=cfg.height)
    except SystemExit:
        uno.close()
        raise

    srv = start_hud_server(args.web, host=args.host, token=args.token)
    LOG.info("Controller running. Press Ctrl+C to stop.")
    try:
        run_loop(cam, uno, tracker, pid, cfg)
    except KeyboardInterrupt:
        pass
    finally:
        srv.shutdown()
        srv.server_close()
        uno.close()
        cam.close()
        LOG.info("Stopped.")
