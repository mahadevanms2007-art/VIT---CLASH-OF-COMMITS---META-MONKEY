"""Validated 115200-baud serial link for the Arduino Uno safety slave."""
from __future__ import annotations

import logging
import pathlib
import re
import sys
import time
from typing import Any

from robot.config import RobotConfig, validate_serial_port
from robot.control import clamp_pwm

try:
    import serial
except ImportError:  # Allow --dry-run and unit testing without pyserial installed
    serial = None

LOG = logging.getLogger("robot.serial")
__all__ = ["DummyUno", "Uno", "parse_uno_line", "serial"]
_DIST_RE = re.compile(r"^D,(-?\d{1,4})(?:,([A-Z0-9_]{2,24}))?$")
_LATCH_RE = re.compile(r"^ERR,LATCHED,([A-Z0-9_]{2,24})$")
_CFG = RobotConfig()


def parse_uno_line(line: str) -> tuple[int | None, str | None]:
    """Parse validated distance and fault state from a single Arduino serial line."""
    clean = line.strip()
    if not clean or len(clean) > 64:
        return None, None
    m_dist = _DIST_RE.match(clean)
    if m_dist:
        val = int(m_dist.group(1))
        if -1 <= val <= 400:
            state = m_dist.group(2) if m_dist.group(2) else None
            return val, state
        return None, None
    m_latch = _LATCH_RE.match(clean)
    if m_latch:
        return None, m_latch.group(1)
    return None, None


class Uno:
    """115200-baud USB serial client for the Arduino Uno motor & ultrasonic safety slave."""

    def __init__(self, port: str = "auto", cfg: RobotConfig = _CFG) -> None:
        if serial is None:
            sys.exit("pyserial is not installed. Run: pip install -r pi/requirements.txt (or use --dry-run).")
        validated_port = validate_serial_port(port)
        if validated_port == "auto":
            dev_dir = pathlib.Path("/dev")
            ports = sorted(
                str(p) for p in (*dev_dir.glob("ttyACM*"), *dev_dir.glob("ttyUSB*"))
            )
        else:
            ports = [validated_port]
        if not ports:
            sys.exit("Arduino not found. Check the USB cable (or run with --dry-run for vision testing).")
        self.cfg = cfg
        self.ser: Any = serial.Serial(ports[0], 115200, timeout=0.02)
        time.sleep(2.2)
        self.ser.reset_input_buffer()
        self.ser.write(b"P\n")
        reply = self.ser.readline().decode(errors="ignore").strip()
        if reply != "PONG":
            LOG.warning("Unexpected Arduino %s handshake reply: %r", ports[0], reply)
        else:
            LOG.info("Arduino %s handshake reply: %s", ports[0], reply)
        self.dist = 200
        self.fault_state = "OK"
        self.connected = True
        self._rx_buf = ""

    def _safe_write(self, payload: bytes) -> bool:
        if not self.connected:
            return False
        try:
            self.ser.write(payload)
            return True
        except OSError as exc:
            LOG.error("Serial write failed (%s); latching SERIAL_DISCONNECTED", exc)
            self.connected = False
            self.fault_state = "SERIAL_DISCONNECTED"
            return False

    def move(self, left: float, right: float, ms: int | None = None) -> None:
        """Send clamped motor pulse within 1..500 ms Arduino watchdog."""
        dur = self.cfg.cmd_ms if ms is None else ms
        dur = max(1, min(500, int(dur)))
        l_pwm = clamp_pwm(left, min_pwm=self.cfg.min_pwm, max_pwm=self.cfg.max_pwm)
        r_pwm = clamp_pwm(right, min_pwm=self.cfg.min_pwm, max_pwm=self.cfg.max_pwm)
        self._safe_write(f"M,{l_pwm},{r_pwm},{dur}\n".encode("ascii"))

    def stop(self) -> None:
        """Send immediate motor stop command."""
        self._safe_write(b"S\n")

    def estop(self) -> None:
        """Send latched emergency-stop command."""
        if self._safe_write(b"E\n"):
            self.fault_state = "FAULT_ESTOP"

    def reset_fault(self) -> bool:
        """Request explicit fault reset; succeeds only if Arduino sensor check passes."""
        if not self._safe_write(b"R\n"):
            return False
        try:
            reply = self.ser.readline().decode(errors="ignore").strip()
            if reply.startswith("OK,RESET"):
                self.fault_state = "OK"
                return True
        except OSError:
            self.connected = False
            self.fault_state = "SERIAL_DISCONNECTED"
        return False

    def poll(self) -> None:
        """Query distance and fault state from Arduino and parse complete serial lines."""
        if not self._safe_write(b"D\n"):
            return
        try:
            n_bytes = max(200, int(getattr(self.ser, "in_waiting", 0)))
            chunk = self.ser.read(n_bytes).decode(errors="ignore")
            if not chunk:
                return
            combined = self._rx_buf + chunk
            lines = combined.split("\n")
            self._rx_buf = lines.pop() if len(lines[-1]) <= 64 else ""
            for line in lines:
                dist_val, state_val = parse_uno_line(line)
                if dist_val is not None:
                    self.dist = dist_val
                if state_val is not None:
                    self.fault_state = state_val
        except OSError as exc:
            LOG.error("Serial read failed (%s); latching SERIAL_DISCONNECTED", exc)
            self.connected = False
            self.fault_state = "SERIAL_DISCONNECTED"

    def close(self) -> None:
        """Stop motors cleanly and close serial port."""
        try:
            self.stop()
        except OSError as exc:
            LOG.debug("Ignoring serial stop error on close: %s", exc)
        finally:
            try:
                self.ser.close()
            except OSError as exc:
                LOG.debug("Ignoring serial close error: %s", exc)


class DummyUno:
    """No-op Arduino stub for --dry-run vision & HUD calibration without hardware."""

    def __init__(self) -> None:
        self.dist = 200
        self.fault_state = "OK"
        self.connected = True
        LOG.info("DummyUno active (--dry-run: serial motor output disabled)")

    def move(self, left: float, right: float, ms: int | None = None) -> None:
        """No-op motor command for dry-run mode."""

    def stop(self) -> None:
        """No-op stop command for dry-run mode."""

    def estop(self) -> None:
        """Latch simulated emergency stop."""
        self.fault_state = "FAULT_ESTOP"

    def reset_fault(self) -> bool:
        """Clear simulated latched fault."""
        self.fault_state = "OK"
        return True

    def poll(self) -> None:
        """No-op ultrasonic poll for dry-run mode."""

    def close(self) -> None:
        """No-op close for dry-run mode."""
