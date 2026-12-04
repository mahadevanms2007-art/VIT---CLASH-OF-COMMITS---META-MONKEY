"""Configuration dataclasses and strict input validators."""
from __future__ import annotations

import json
import pathlib
import re
import urllib.parse
from dataclasses import dataclass, field
from typing import Any

DEFAULT_CONFIG_PATH = pathlib.Path(__file__).resolve().parent.parent / "config.json"
_PORT_RE = re.compile(r"^(?:auto|/dev/tty(?:ACM|USB|S|AMA)\d+|/dev/pts/\d+|COM\d+)$")
_VIDEO_SUFFIXES = {".avi", ".mp4", ".mkv", ".mjpg"}
_HSV_LEN = 3
_MAX_HUE = 179
_MAX_BYTE = 255


@dataclass(frozen=True)
class PidConfig:
    """PID steering controller parameters."""

    kp: float = 0.28
    ki: float = 0.015
    kd: float = 0.08
    integral_limit: float = 180.0


@dataclass(frozen=True)
class RobotConfig:
    """Complete configuration for vision, control, safety, and diagnostics HUD."""

    green_lo: tuple[int, int, int] = (35, 55, 45)
    green_hi: tuple[int, int, int] = (95, 255, 255)
    width: int = 320
    height: int = 240
    near_top: int = 170
    near_bot: int = 240
    far_top: int = 90
    far_bot: int = 170
    min_pixels: int = 300
    band_min_area: int = 80
    center_offset: float = 0.0
    out_tol_px: float = 30.0
    in_tol_px: float = 15.0
    forward_pwm: int = 150
    max_pwm: int = 175
    min_pwm: int = 130
    pivot_pwm: int = 135
    max_pwm_step: int = 40
    pid: PidConfig = field(default_factory=PidConfig)
    settle_s: float = 0.35
    recentre_timeout_s: float = 12.0
    line_loss_grace_frames: int = 2
    stop_cm: int = 20
    cmd_ms: int = 200
    frame_timeout_s: float = 0.5
    web_host: str = "127.0.0.1"
    web_port: int = 8080

    def __post_init__(self) -> None:
        """Validate frame geometry, HSV bounds, PWM safety limits, and timings."""
        self._validate_vision_bounds()
        self._validate_control_and_timing()

    def _validate_vision_bounds(self) -> None:
        if not (64 <= self.width <= 1920 and 64 <= self.height <= 1080):
            raise ValueError("Invalid frame dimensions")
        if not (0 <= self.far_top < self.far_bot <= self.near_top < self.near_bot <= self.height):
            raise ValueError("Invalid band boundaries")
        if not (0 <= self.green_lo[0] <= self.green_hi[0] <= _MAX_HUE):
            raise ValueError("Invalid HSV hue bounds")
        for idx in (1, 2):
            if not (0 <= self.green_lo[idx] <= self.green_hi[idx] <= _MAX_BYTE):
                raise ValueError("Invalid HSV saturation/value bounds")
        if self.min_pixels <= 0 or self.band_min_area <= 0:
            raise ValueError("Vision pixel thresholds must be positive")

    def _validate_control_and_timing(self) -> None:
        if not (0 < self.in_tol_px < self.out_tol_px):
            raise ValueError("in_tol_px must be positive and less than out_tol_px")
        if not (0 <= self.min_pwm <= self.max_pwm <= _MAX_BYTE) or self.max_pwm_step <= 0:
            raise ValueError("Invalid PWM limits")
        if self.stop_cm <= 0 or self.settle_s < 0 or self.recentre_timeout_s <= 0 or self.frame_timeout_s <= 0:
            raise ValueError("Safety distances and timings must be valid")
        if self.line_loss_grace_frames < 0:
            raise ValueError("line_loss_grace_frames must be non-negative")
        if not (1 <= self.cmd_ms <= 500):
            raise ValueError("cmd_ms must be within 1..500 ms watchdog")
        if not (1 <= self.web_port <= 65535):
            raise ValueError("web_port must be 1..65535")


def _parse_hsv_triplet(raw_val: Any, default: tuple[int, int, int]) -> tuple[int, int, int]:
    if raw_val is None:
        return default
    if not isinstance(raw_val, list) or len(raw_val) != _HSV_LEN:
        raise ValueError("green_lo and green_hi must have 3 HSV components")
    return (int(raw_val[0]), int(raw_val[1]), int(raw_val[2]))


def load_config(path: str | pathlib.Path | None = None) -> RobotConfig:
    """Load and validate RobotConfig from JSON file."""
    defaults = RobotConfig()
    cfg_path = pathlib.Path(path) if path else DEFAULT_CONFIG_PATH
    with cfg_path.open(encoding="utf-8") as fh:
        raw: Any = json.load(fh)
    if not isinstance(raw, dict):
        raise ValueError("Configuration root must be a JSON object")

    pid_raw = raw.get("pid", {})
    if not isinstance(pid_raw, dict):
        raise ValueError("Configuration 'pid' section must be a JSON object")
    pid = PidConfig(
        kp=float(pid_raw.get("kp", defaults.pid.kp)),
        ki=float(pid_raw.get("ki", defaults.pid.ki)),
        kd=float(pid_raw.get("kd", defaults.pid.kd)),
        integral_limit=float(pid_raw.get("integral_limit", defaults.pid.integral_limit)),
    )
    lo = _parse_hsv_triplet(raw.get("green_lo"), defaults.green_lo)
    hi = _parse_hsv_triplet(raw.get("green_hi"), defaults.green_hi)
    return RobotConfig(
        green_lo=lo,
        green_hi=hi,
        width=int(raw.get("width", defaults.width)),
        height=int(raw.get("height", defaults.height)),
        near_top=int(raw.get("near_top", defaults.near_top)),
        near_bot=int(raw.get("near_bot", defaults.near_bot)),
        far_top=int(raw.get("far_top", defaults.far_top)),
        far_bot=int(raw.get("far_bot", defaults.far_bot)),
        min_pixels=int(raw.get("min_pixels", defaults.min_pixels)),
        band_min_area=int(raw.get("band_min_area", defaults.band_min_area)),
        center_offset=float(raw.get("center_offset", defaults.center_offset)),
        out_tol_px=float(raw.get("out_tol_px", defaults.out_tol_px)),
        in_tol_px=float(raw.get("in_tol_px", defaults.in_tol_px)),
        forward_pwm=int(raw.get("forward_pwm", defaults.forward_pwm)),
        max_pwm=int(raw.get("max_pwm", defaults.max_pwm)),
        min_pwm=int(raw.get("min_pwm", defaults.min_pwm)),
        pivot_pwm=int(raw.get("pivot_pwm", defaults.pivot_pwm)),
        max_pwm_step=int(raw.get("max_pwm_step", defaults.max_pwm_step)),
        pid=pid,
        settle_s=float(raw.get("settle_s", defaults.settle_s)),
        recentre_timeout_s=float(raw.get("recentre_timeout_s", defaults.recentre_timeout_s)),
        line_loss_grace_frames=int(raw.get("line_loss_grace_frames", defaults.line_loss_grace_frames)),
        stop_cm=int(raw.get("stop_cm", defaults.stop_cm)),
        cmd_ms=int(raw.get("cmd_ms", defaults.cmd_ms)),
        frame_timeout_s=float(raw.get("frame_timeout_s", defaults.frame_timeout_s)),
        web_host=str(raw.get("web_host", defaults.web_host)),
        web_port=int(raw.get("web_port", defaults.web_port)),
    )


def validate_camera_source(camera: str) -> int | str:
    """Validate camera index, V4L2 device, test video file, or loopback HTTP MJPEG stream."""
    cleaned = camera.strip()
    if not cleaned:
        raise ValueError("Camera source cannot be empty")
    if cleaned.isdigit():
        idx = int(cleaned)
        if not (0 <= idx <= 16):
            raise ValueError("Camera index must be 0..16")
        return idx
    parsed = urllib.parse.urlparse(cleaned)
    if parsed.scheme in {"http", "https"}:
        if parsed.scheme == "http" and parsed.hostname in {"127.0.0.1", "localhost"}:
            return cleaned
        raise ValueError(f"Unsupported or unsafe camera URL: {camera!r}")
    if cleaned.startswith(("/dev/v4l/", "/dev/video")):
        return cleaned
    p = pathlib.Path(cleaned)
    if p.suffix.lower() in _VIDEO_SUFFIXES and ".." not in p.parts:
        return cleaned
    raise ValueError(f"Unsupported or unsafe camera source: {camera!r}")


def validate_serial_port(port: str) -> str:
    """Validate serial port identifier against safe device naming patterns."""
    cleaned = port.strip()
    if not _PORT_RE.match(cleaned):
        raise ValueError(f"Invalid serial port format: {port!r}")
    return cleaned
