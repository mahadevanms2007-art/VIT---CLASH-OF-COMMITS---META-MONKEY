"""Modular robot package for 4WD green line following."""
from robot.config import PidConfig, RobotConfig, load_config, validate_camera_source, validate_serial_port
from robot.control import PidController, clamp_pwm, ramp_pwm, step_fsm
from robot.hud import HudHandler, HudState, render_hud_jpeg, start_hud_server
from robot.serial_link import DummyUno, Uno
from robot.vision import VisionTracker, band_cx, find_tape, find_tape_detailed

__all__ = [
    "DummyUno",
    "HudHandler",
    "HudState",
    "PidConfig",
    "PidController",
    "RobotConfig",
    "Uno",
    "VisionTracker",
    "band_cx",
    "clamp_pwm",
    "find_tape",
    "find_tape_detailed",
    "load_config",
    "ramp_pwm",
    "render_hud_jpeg",
    "start_hud_server",
    "step_fsm",
    "validate_camera_source",
    "validate_serial_port",
]
