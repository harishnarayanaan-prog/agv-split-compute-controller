"""Read-only HTTP HUD server with token auth, per-IP limits, and on-demand JPEG encode."""

from __future__ import annotations

import hmac
import json
import logging
import threading
import time
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, TypedDict

import cv2
import numpy as np
from numpy.typing import NDArray

from robot.config import RobotConfig

LOG = logging.getLogger("robot.hud")
_CFG = RobotConfig()


class HudState(TypedDict):
    """Shared telemetry dictionary rendered onto the HUD."""

    frame: NDArray[np.uint8] | None
    mask: NDArray[np.uint8] | None
    err: float
    curvature_px: float
    confidence: float
    status: str
    reason: str
    lighting_warning: str
    dist: int
    fault: str
    pwm_l: int
    pwm_r: int
    connected: bool


STATE: HudState = {
    "frame": None,
    "mask": None,
    "err": 0.0,
    "curvature_px": 0.0,
    "confidence": 0.0,
    "status": "starting",
    "reason": "",
    "lighting_warning": "",
    "dist": -1,
    "fault": "OK",
    "pwm_l": 0,
    "pwm_r": 0,
    "connected": False,
}

_STATE_LOCK = threading.RLock()
_JPEG_CACHE_LOCK = threading.Lock()
_LAST_JPEG: bytes | None = None
_LAST_JPEG_TS: float = 0.0
_HUD_BUF: NDArray[np.uint8] | None = None
_HUD_BUF_SHAPE: tuple[int, int] = (0, 0)
_LOOPBACK_HOSTS = {"127.0.0.1", "::1", "localhost"}


def update_state(**fields: Any) -> None:
    """Thread-safe partial update of shared HUD telemetry STATE."""
    with _STATE_LOCK:
        for key, value in fields.items():
            if key in STATE:
                STATE[key] = value  # type: ignore[literal-required]


def snapshot_state() -> HudState:
    """Return a consistent snapshot of shared HUD telemetry STATE."""
    with _STATE_LOCK:
        return dict(STATE)  # type: ignore[return-value]


def render_hud_jpeg(
    state: HudState = STATE,
    cfg: RobotConfig = _CFG,
    min_interval_s: float = 0.0,
    jpeg_quality: int = 60,
) -> bytes | None:
    """Compose side-by-side camera + green mask HUD image and encode as JPEG bytes."""
    global _LAST_JPEG, _LAST_JPEG_TS, _HUD_BUF, _HUD_BUF_SHAPE
    snap = snapshot_state() if state is STATE else state
    f = snap["frame"]
    if f is None:
        return None
    now = time.monotonic()
    with _JPEG_CACHE_LOCK:
        if (
            min_interval_s > 0.0
            and _LAST_JPEG is not None
            and (now - _LAST_JPEG_TS) < min_interval_s
        ):
            return _LAST_JPEG

        w, h = cfg.width, cfg.height
        if _HUD_BUF is None or (h, w) != _HUD_BUF_SHAPE:
            _HUD_BUF = np.empty((h, w * 2, 3), dtype=np.uint8)
            _HUD_BUF_SHAPE = (h, w)
        img = _HUD_BUF
        left = img[:, :w]
        right = img[:, w:]
        if f.shape[0] == h and f.shape[1] == w:
            np.copyto(left, f)
        else:
            cv2.resize(f, (w, h), dst=left)
        cv2.line(left, (w // 2, 0), (w // 2, h), (255, 255, 0), 1)
        for y in (cfg.far_top, cfg.near_top, cfg.near_bot - 1):
            cv2.line(left, (0, y), (w, y), (0, 200, 255), 1)
        m = snap["mask"]
        if m is not None:
            m_resized = m if (m.shape[0] == h and m.shape[1] == w) else cv2.resize(m, (w, h))
            cv2.cvtColor(m_resized, cv2.COLOR_GRAY2BGR, dst=right)
        else:
            right.fill(0)
        warn_txt = f" [{snap['lighting_warning']}]" if snap.get("lighting_warning") else ""
        cv2.putText(
            img,
            (snap["status"] + warn_txt)[:58],
            (4, 16),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            (0, 255, 0),
            1,
        )
        cv2.putText(
            img,
            f"err={snap['err']:+.0f}px  conf={snap['confidence']:.2f}  "
            f"dist={snap['dist']}cm  {snap['fault']}",
            (4, h - 8),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.44,
            (0, 255, 255),
            1,
        )
        q = max(10, min(95, int(jpeg_quality)))
        ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, q])
        if not ok:
            return None
        data = jpg.tobytes()
        _LAST_JPEG = data
        _LAST_JPEG_TS = now
        return data


class HudHandler(BaseHTTPRequestHandler):
    """Read-only HTTP HUD handler for /, /stream MJPEG, and /status.json."""

    auth_token: str | None = None
    jpeg_quality: int = 60
    max_conns_per_ip: int = 4
    _conn_lock = threading.Lock()
    _ip_conns: dict[str, int] = {}
    _active_streams: int = 0

    def setup(self) -> None:
        self.request.settimeout(5.0)
        super().setup()

    def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
        return

    @classmethod
    def has_active_streams(cls) -> bool:
        """Return True when at least one /stream client is connected."""
        with cls._conn_lock:
            return cls._active_streams > 0

    def _send_common_headers(self) -> None:
        self.send_header(
            "Content-Security-Policy",
            "default-src 'self'; script-src 'none'; style-src 'self'; "
            "img-src 'self'; object-src 'none'; frame-ancestors 'none'; base-uri 'self'",
        )
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("X-Frame-Options", "DENY")
        self.send_header("Cross-Origin-Resource-Policy", "same-origin")
        self.send_header("Referrer-Policy", "no-referrer")
        self.send_header("Cache-Control", "no-store")

    def _is_authorized(self) -> bool:
        if not self.auth_token:
            return True
        hdr = self.headers.get("Authorization", "")
        if hdr.startswith("Bearer ") and hmac.compare_digest(hdr[7:], self.auth_token):
            return True
        x_tok = self.headers.get("X-HUD-Token", "")
        if x_tok and hmac.compare_digest(x_tok, self.auth_token):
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

    def _method_not_allowed(self) -> None:
        self.send_response(405)
        self._send_common_headers()
        self.send_header("Allow", "GET, HEAD")
        self.send_header("Content-Type", "text/plain; charset=utf-8")
        self.end_headers()
        self.wfile.write(b"Method Not Allowed")

    do_POST = _method_not_allowed
    do_PUT = _method_not_allowed
    do_DELETE = _method_not_allowed
    do_PATCH = _method_not_allowed
    do_OPTIONS = _method_not_allowed

    def do_HEAD(self) -> None:  # noqa: N802
        self._handle_get(send_body=False)

    def do_GET(self) -> None:  # noqa: N802
        self._handle_get(send_body=True)

    def _handle_get(self, send_body: bool) -> None:
        if not self._acquire_ip_slot():
            self.send_response(429)
            self._send_common_headers()
            self.send_header("Content-Type", "text/plain; charset=utf-8")
            self.end_headers()
            if send_body:
                self.wfile.write(b"Too many concurrent connections")
            return
        try:
            if not self._is_authorized():
                self.send_response(401)
                self._send_common_headers()
                self.send_header("Content-Type", "text/plain; charset=utf-8")
                self.end_headers()
                if send_body:
                    self.wfile.write(b"Unauthorized")
                return

            path = urllib.parse.urlparse(self.path).path
            if path == "/stream":
                self.send_response(200)
                self._send_common_headers()
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.end_headers()
                if not send_body:
                    return
                with self._conn_lock:
                    type(self)._active_streams += 1
                try:
                    while True:
                        jpg = render_hud_jpeg(min_interval_s=0.1, jpeg_quality=self.jpeg_quality)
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
                    with self._conn_lock:
                        type(self)._active_streams = max(0, type(self)._active_streams - 1)
            elif path == "/status.json":
                snap = snapshot_state()
                payload = json.dumps(
                    {
                        "status": snap["status"],
                        "reason": snap.get("reason", ""),
                        "lighting_warning": snap.get("lighting_warning", ""),
                        "err": round(snap["err"], 2),
                        "curvature_px": round(snap.get("curvature_px", 0.0), 2),
                        "confidence": snap["confidence"],
                        "dist_cm": snap["dist"],
                        "fault": snap["fault"],
                        "pwm_l": snap["pwm_l"],
                        "pwm_r": snap["pwm_r"],
                        "connected": snap["connected"],
                    }
                ).encode("utf-8")
                self.send_response(200)
                self._send_common_headers()
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.end_headers()
                if send_body:
                    self.wfile.write(payload)
            elif path == "/hud.css":
                css = (
                    b"body{background:#111;color:#eee;text-align:center;font-family:sans-serif;margin:1rem}"
                    b"img{width:95%;max-width:960px;border:1px solid #334;border-radius:8px}"
                )
                self.send_response(200)
                self._send_common_headers()
                self.send_header("Content-Type", "text/css; charset=utf-8")
                self.end_headers()
                if send_body:
                    self.wfile.write(css)
            elif path in ("/", "/index.html"):
                page = (
                    b"<!doctype html><html lang='en'><head><meta charset='utf-8'>"
                    b"<title>4WD Robot HUD</title>"
                    b"<link rel='stylesheet' href='/hud.css'></head><body>"
                    b"<h3>4WD Green Line Robot - Read-Only Live HUD (camera | green mask)</h3>"
                    b"<img src='/stream' alt='Live robot camera and green HSV mask'></body></html>"
                )
                self.send_response(200)
                self._send_common_headers()
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.end_headers()
                if send_body:
                    self.wfile.write(page)
            else:
                self.send_response(404)
                self._send_common_headers()
                self.send_header("Content-Type", "text/plain; charset=utf-8")
                self.end_headers()
                if send_body:
                    self.wfile.write(b"Not found")
        finally:
            self._release_ip_slot()


def start_hud_server(
    port: int,
    host: str = _CFG.web_host,
    token: str | None = None,
    jpeg_quality: int = 60,
) -> ThreadingHTTPServer:
    """Start daemon HTTP HUD server; fails closed on non-loopback without token."""
    if host not in _LOOPBACK_HOSTS and not token:
        raise ValueError(
            f"Refusing unauthenticated non-loopback HUD bind on {host!r}; "
            "supply --hud-token or HUD_TOKEN."
        )
    HudHandler.auth_token = token
    HudHandler.jpeg_quality = jpeg_quality
    ThreadingHTTPServer.daemon_threads = True
    try:
        srv = ThreadingHTTPServer((host, port), HudHandler)
    except OSError as exc:
        LOG.error("Cannot bind HUD server on %s:%d (%s)", host, port, exc)
        raise SystemExit(f"HUD port {port} on {host} unavailable: {exc}") from exc
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    LOG.info(
        "Live HUD server listening at http://%s:%d (auth=%s)",
        host,
        port,
        "enabled" if token else "loopback",
    )
    return srv
