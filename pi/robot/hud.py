"""Read-only HTTP HUD server with token auth, per-IP limits, and on-demand JPEG encode."""
from __future__ import annotations

import hmac
import json
import logging
import threading
import time
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, ClassVar, TypedDict

import cv2
import numpy as np
from numpy.typing import NDArray

from robot.config import RobotConfig

LOG = logging.getLogger("robot.hud")
_CFG = RobotConfig()
_HUD_CSS = (
    b"body{margin:0;padding:1.5rem;background:#0b1018;color:#e2e8f0;"
    b"text-align:center;font-family:system-ui,-apple-system,sans-serif}"
    b"h1{font-size:1.2rem;margin:0 0 1rem}"
    b"img{width:95%;max-width:960px;border:1px solid #1e293b;border-radius:8px}"
)
_HUD_HTML = (
    b"<!doctype html><html lang='en'><head><meta charset='utf-8'>"
    b"<meta name='viewport' content='width=device-width,initial-scale=1'>"
    b"<title>4WD Green Line Robot - Read-Only Live HUD</title>"
    b"<link rel='stylesheet' href='/styles.css'></head>"
    b"<body><main><h1>4WD Green Line Robot - Read-Only Live HUD (camera | green mask)</h1>"
    b"<img src='/stream' alt='Live robot camera and green HSV mask'></main></body></html>"
)


class HudState(TypedDict):
    """Shared telemetry dictionary rendered onto the HUD."""

    frame: NDArray[np.uint8] | None
    mask: NDArray[np.uint8] | None
    err: float
    confidence: float
    status: str
    dist: int
    fault: str
    pwm_l: int
    pwm_r: int
    connected: bool


STATE: HudState = {
    "frame": None,
    "mask": None,
    "err": 0.0,
    "confidence": 0.0,
    "status": "starting",
    "dist": -1,
    "fault": "OK",
    "pwm_l": 0,
    "pwm_r": 0,
    "connected": False,
}

_JPEG_CACHE_LOCK = threading.Lock()
_LAST_JPEG: bytes | None = None
_LAST_JPEG_TS: float = 0.0
_LAST_JPEG_KEY: tuple[int, str, int, str] | None = None


def render_hud_jpeg(
    state: HudState = STATE,
    cfg: RobotConfig = _CFG,
    min_interval_s: float = 0.0,
) -> bytes | None:
    """Compose side-by-side camera + green mask HUD image and encode as JPEG bytes."""
    global _LAST_JPEG, _LAST_JPEG_TS, _LAST_JPEG_KEY
    f = state["frame"]
    if f is None:
        return None
    now = time.monotonic()
    key = (id(f), state["status"], state["dist"], state["fault"])
    with _JPEG_CACHE_LOCK:
        if (
            min_interval_s > 0.0
            and _LAST_JPEG is not None
            and key == _LAST_JPEG_KEY
            and (now - _LAST_JPEG_TS) < min_interval_s
        ):
            return _LAST_JPEG

    left = cv2.resize(f, (cfg.width, cfg.height))
    cv2.line(left, (cfg.width // 2, 0), (cfg.width // 2, cfg.height), (255, 255, 0), 1)
    for y in (cfg.far_top, cfg.near_top, cfg.near_bot - 1):
        cv2.line(left, (0, y), (cfg.width, y), (0, 200, 255), 1)
    m = state["mask"]
    right = (
        cv2.cvtColor(cv2.resize(m, (cfg.width, cfg.height)), cv2.COLOR_GRAY2BGR)
        if m is not None
        else np.zeros_like(left)
    )
    img = np.hstack([left, right])
    cv2.putText(img, state["status"][:58], (4, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 1)
    cv2.putText(
        img,
        f"err={state['err']:+.0f}px  conf={state['confidence']:.2f}  dist={state['dist']}cm  {state['fault']}",
        (4, cfg.height - 8),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.44,
        (0, 255, 255),
        1,
    )
    ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 60])
    if not ok:
        return None
    data = jpg.tobytes()
    with _JPEG_CACHE_LOCK:
        _LAST_JPEG = data
        _LAST_JPEG_TS = now
        _LAST_JPEG_KEY = key
    return data


class HudHandler(BaseHTTPRequestHandler):
    """Read-only HTTP server handler for HUD (/), MJPEG stream (/stream), and telemetry (/status.json)."""

    auth_token: ClassVar[str | None] = None
    max_conns_per_ip: ClassVar[int] = 4
    max_active_streams: ClassVar[int] = 8
    _conn_lock: ClassVar[threading.Lock] = threading.Lock()
    _ip_conns: ClassVar[dict[str, int]] = {}
    _active_streams: ClassVar[int] = 0

    def setup(self) -> None:
        """Apply socket read timeout before handling HTTP request."""
        self.request.settimeout(5.0)
        super().setup()

    def log_message(self, format: str, *args: Any) -> None:
        """Silence default stderr access logs."""

    def _send_common_headers(self) -> None:
        self.send_header(
            "Content-Security-Policy",
            "default-src 'self'; img-src 'self'; style-src 'self'; "
            "object-src 'none'; frame-ancestors 'none'; base-uri 'self'",
        )
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("X-Frame-Options", "DENY")
        self.send_header("Referrer-Policy", "no-referrer")
        self.send_header("Cache-Control", "no-store")

    def _send_bytes(self, code: int, content_type: str, body: bytes) -> None:
        self.send_response(code)
        self._send_common_headers()
        self.send_header("Content-Type", content_type)
        self.end_headers()
        self.wfile.write(body)

    def _is_authorized(self) -> bool:
        if not self.auth_token:
            return True
        hdr = self.headers.get("Authorization", "")
        if hdr.startswith("Bearer ") and hmac.compare_digest(hdr[7:], self.auth_token):
            return True
        q = urllib.parse.parse_qs(urllib.parse.urlparse(self.path).query)
        tok = q.get("token", [""])[0]
        return bool(tok) and hmac.compare_digest(tok, self.auth_token)

    def _acquire_ip_slot(self) -> bool:
        ip = self.client_address[0]
        with self._conn_lock:
            cur = self._ip_conns.get(ip, 0)
            if cur >= self.max_conns_per_ip:
                return False
            self._ip_conns[ip] = cur + 1
            return True

    def _release_ip_slot(self) -> None:
        ip = self.client_address[0]
        with self._conn_lock:
            cur = self._ip_conns.get(ip, 0)
            if cur <= 1:
                self._ip_conns.pop(ip, None)
            else:
                self._ip_conns[ip] = cur - 1

    def _acquire_stream_slot(self) -> bool:
        with self._conn_lock:
            if type(self)._active_streams >= self.max_active_streams:
                return False
            type(self)._active_streams += 1
            return True

    def _release_stream_slot(self) -> None:
        with self._conn_lock:
            type(self)._active_streams = max(0, type(self)._active_streams - 1)

    def _handle_stream(self) -> None:
        if not self._acquire_stream_slot():
            self._send_bytes(503, "text/plain; charset=utf-8", b"Too many active streams")
            return
        self.send_response(200)
        self._send_common_headers()
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.end_headers()
        try:
            while True:
                jpg = render_hud_jpeg(min_interval_s=0.1)
                if jpg:
                    self.wfile.write(
                        b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                        + str(len(jpg)).encode("ascii")
                        + b"\r\n\r\n"
                        + jpg
                        + b"\r\n"
                    )
                    self.wfile.flush()
                time.sleep(0.1)
        except (BrokenPipeError, ConnectionResetError, TimeoutError, OSError):
            pass
        finally:
            self._release_stream_slot()

    def _handle_status(self) -> None:
        payload = json.dumps(
            {
                "status": STATE["status"],
                "err": round(STATE["err"], 2),
                "confidence": STATE["confidence"],
                "dist_cm": STATE["dist"],
                "fault": STATE["fault"],
                "pwm_l": STATE["pwm_l"],
                "pwm_r": STATE["pwm_r"],
                "connected": STATE["connected"],
            }
        ).encode("utf-8")
        self._send_bytes(200, "application/json; charset=utf-8", payload)

    def do_GET(self) -> None:
        """Serve read-only HUD page, stylesheet, MJPEG stream, and JSON status."""
        if not self._acquire_ip_slot():
            self._send_bytes(429, "text/plain; charset=utf-8", b"Too many concurrent connections")
            return
        try:
            if not self._is_authorized():
                self._send_bytes(401, "text/plain; charset=utf-8", b"Unauthorized")
                return

            path = urllib.parse.urlparse(self.path).path
            if path == "/stream":
                self._handle_stream()
            elif path == "/status.json":
                self._handle_status()
            elif path == "/styles.css":
                self._send_bytes(200, "text/css; charset=utf-8", _HUD_CSS)
            elif path in ("/", "/index.html"):
                self._send_bytes(200, "text/html; charset=utf-8", _HUD_HTML)
            else:
                self._send_bytes(404, "text/plain; charset=utf-8", b"Not found")
        finally:
            self._release_ip_slot()


def start_hud_server(port: int, host: str = _CFG.web_host, token: str | None = None) -> ThreadingHTTPServer:
    """Start daemon HTTP server for read-only live HUD diagnostics."""
    HudHandler.auth_token = token
    ThreadingHTTPServer.daemon_threads = True
    srv = ThreadingHTTPServer((host, port), HudHandler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    LOG.info("Live HUD server listening at http://%s:%d", host, port)
    return srv
