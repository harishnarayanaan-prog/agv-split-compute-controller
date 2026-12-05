"""Read-only HTTP/HTTPS MJPEG HUD server with header auth, rate limits, and TLS."""

from __future__ import annotations

import hmac
import ipaddress
import json
import logging
import pathlib
import ssl
import sys
import threading
import time
import urllib.parse
from collections import OrderedDict, deque
from collections.abc import Mapping
from dataclasses import dataclass, field
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import ClassVar, TypedDict

import cv2
import numpy as np
from numpy.typing import NDArray

from robot.config import RobotConfig
from robot.enums import FaultState

LOG = logging.getLogger("robot.hud")
_CFG = RobotConfig()
_MIN_JPEG_Q = 10
_MAX_JPEG_Q = 95
_HUD_PANEL_W = 640
_HUD_PANEL_H = 240
_COLOR_PASS = (0, 220, 0)
_COLOR_FAIL = (0, 0, 255)
_COLOR_WARN = (0, 200, 255)
_LINE_HUD_WARN_Y = 48
_TEXT_HUD_LINE_1_Y = 24
_CSP_HEADER = (
    "default-src 'self'; script-src 'none'; style-src 'self'; "
    "img-src 'self'; object-src 'none'; frame-ancestors 'none'; base-uri 'self'"
)
_HUD_CSS = (
    b"body{background:#111;color:#eee;text-align:center;font-family:sans-serif;margin:1rem}"
    b"img{width:95%;max-width:960px;border:1px solid #334;border-radius:8px}"
)
_HUD_HTML = (
    b"<!doctype html><html lang='en'><head><meta charset='utf-8'>"
    b"<title>4WD Robot HUD</title>"
    b"<link rel='stylesheet' href='/hud.css'></head><body>"
    b"<h3>4WD Green Line Robot - Read-Only Live HUD (camera | green mask)</h3>"
    b"<img src='/stream' alt='Live robot camera and green HSV mask'></body></html>"
)


class HudSnapshot(TypedDict):
    """JSON-serializable subset of HudState without raw NumPy frame/mask arrays."""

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


class HudState(HudSnapshot):
    """Thread-safe shared telemetry snapshot exposed over HTTP HUD routes."""

    frame: NDArray[np.uint8] | None
    mask: NDArray[np.uint8] | None


_STATE_LOCK = threading.Lock()
STATE: HudState = {
    "frame": None,
    "mask": None,
    "err": 0.0,
    "curvature_px": 0.0,
    "confidence": 0.0,
    "status": "starting",
    "reason": "",
    "lighting_warning": "",
    "dist": _CFG.stop_cm,
    "fault": FaultState.OK,
    "pwm_l": 0,
    "pwm_r": 0,
    "connected": False,
}


def _draw_hud_overlay(
    combo: NDArray[np.uint8],
    frame: NDArray[np.uint8],
    mask: NDArray[np.uint8] | None,
    *,
    st: str,
    warn: str,
    dist: int,
    flt: str,
    pwm_l: int,
    pwm_r: int,
    conf: float,
    err: float,
) -> None:
    """Composite live frame, HSV mask panel, ROI guide lines, and status overlay in-place."""
    h, w = frame.shape[:2]
    combo[:, :w] = frame
    if mask is not None and mask.shape[:2] == (h, w):
        combo[:, w:] = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
    else:
        combo[:, w:] = 0

    cx = w // 2
    cv2.line(combo, (cx, 0), (cx, h), (180, 180, 180), 1)
    cv2.line(combo, (0, _CFG.far_top), (w, _CFG.far_top), (255, 255, 0), 1)
    cv2.line(combo, (0, _CFG.near_top), (w, _CFG.near_top), (255, 255, 0), 1)
    color = _COLOR_FAIL if ("STOP" in st or "OFF" in st) else _COLOR_PASS
    hud_text = f"{st} err={err:+.0f} d={dist}cm f={flt} c={conf:.2f} P=({pwm_l},{pwm_r})"
    cv2.putText(
        combo,
        hud_text[:80],
        (8, _TEXT_HUD_LINE_1_Y),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.45,
        color,
        1,
    )
    if warn:
        cv2.putText(
            combo,
            warn[:32],
            (8, _LINE_HUD_WARN_Y),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            _COLOR_WARN,
            1,
        )


@dataclass
class HudRenderCache:
    """Thread-safe pre-allocated buffer and throttle cache for HUD JPEG frames."""

    _lock: threading.Lock = field(default_factory=threading.Lock)
    _buf: NDArray[np.uint8] | None = None
    _shape: tuple[int, int] | None = None
    _last_jpeg: bytes | None = None
    _last_ts: float = 0.0

    def get_canvas(self, height: int, width: int) -> NDArray[np.uint8]:
        """Return zero-initialized composite buffer sized for side-by-side frame + mask."""
        target = (height, width * 2)
        if self._buf is None or self._shape != target:
            self._buf = np.zeros((target[0], target[1], 3), dtype=np.uint8)
            self._shape = target
        return self._buf

    def render(
        self,
        state: Mapping[str, object] | None = None,
        min_interval_s: float = 0.0,
        jpeg_quality: int = _CFG.hud_jpeg_quality,
    ) -> bytes | None:
        """Encode latest side-by-side RGB + HSV mask overlay into JPEG with optional throttling."""
        now = time.monotonic()
        with self._lock:
            is_cached = (
                min_interval_s > 0.0
                and state is None
                and self._last_jpeg is not None
                and (now - self._last_ts) < min_interval_s
            )
            if is_cached:
                return self._last_jpeg

            frame, mask, st, warn, dist, flt, pwm_l, pwm_r, conf, err = _extract_render_inputs(
                state
            )
            if frame is None:
                return None

            h, w = frame.shape[:2]
            combo = self.get_canvas(h, w)
            _draw_hud_overlay(
                combo,
                frame,
                mask,
                st=st,
                warn=warn,
                dist=dist,
                flt=flt,
                pwm_l=pwm_l,
                pwm_r=pwm_r,
                conf=conf,
                err=err,
            )

            quality = max(_MIN_JPEG_Q, min(_MAX_JPEG_Q, int(jpeg_quality)))
            ok, buf = cv2.imencode(".jpg", combo, [int(cv2.IMWRITE_JPEG_QUALITY), quality])
            if not ok:
                return None
            self._last_jpeg = bytes(buf)
            self._last_ts = now
            return self._last_jpeg


RENDER_CACHE = HudRenderCache()


def _extract_render_inputs(
    override: Mapping[str, object] | None = None,
) -> tuple[
    NDArray[np.uint8] | None,
    NDArray[np.uint8] | None,
    str,
    str,
    int,
    str,
    int,
    int,
    float,
    float,
]:
    if override is not None:
        raw_frame = override.get("frame")
        raw_mask = override.get("mask")
        frame_arr = raw_frame.copy() if isinstance(raw_frame, np.ndarray) else None
        mask_arr = raw_mask.copy() if isinstance(raw_mask, np.ndarray) else None
        return (
            frame_arr,
            mask_arr,
            str(override.get("status", "")),
            str(override.get("lighting_warning", "")),
            int(str(override.get("dist", 0))),
            str(override.get("fault", FaultState.OK)),
            int(str(override.get("pwm_l", 0))),
            int(str(override.get("pwm_r", 0))),
            float(str(override.get("confidence", 0.0))),
            float(str(override.get("err", 0.0))),
        )
    with _STATE_LOCK:
        raw_frame = STATE["frame"]
        raw_mask = STATE["mask"]
        return (
            None if raw_frame is None else raw_frame.copy(),
            None if raw_mask is None else raw_mask.copy(),
            str(STATE["status"]),
            str(STATE["lighting_warning"]),
            int(STATE["dist"]),
            str(STATE["fault"]),
            int(STATE["pwm_l"]),
            int(STATE["pwm_r"]),
            float(STATE["confidence"]),
            float(STATE["err"]),
        )


def update_state(**kwargs: object) -> None:
    """Atomically update one or more fields in the shared HUD telemetry dictionary."""
    with _STATE_LOCK:
        for key, value in kwargs.items():
            if key in STATE:
                STATE[key] = value  # type: ignore[literal-required]


def snapshot_state() -> HudSnapshot:
    """Return thread-safe JSON-serializable telemetry snapshot."""
    with _STATE_LOCK:
        return {
            "err": STATE["err"],
            "curvature_px": STATE["curvature_px"],
            "confidence": STATE["confidence"],
            "status": STATE["status"],
            "reason": STATE["reason"],
            "lighting_warning": STATE["lighting_warning"],
            "dist": STATE["dist"],
            "fault": STATE["fault"],
            "pwm_l": STATE["pwm_l"],
            "pwm_r": STATE["pwm_r"],
            "connected": STATE["connected"],
        }


def render_hud_jpeg(
    state: Mapping[str, object] | None = None,
    min_interval_s: float = 0.0,
    jpeg_quality: int = _CFG.hud_jpeg_quality,
    *,
    cache: HudRenderCache = RENDER_CACHE,
) -> bytes | None:
    """Encode side-by-side live frame + green HSV mask overlay into throttled JPEG bytes."""
    return cache.render(state=state, min_interval_s=min_interval_s, jpeg_quality=jpeg_quality)


class HudHandler(BaseHTTPRequestHandler):
    """Read-only HTTP request handler enforcing header auth, rate limits, and security headers."""

    auth_token: str | None = None
    max_conns_per_ip: int = 8
    rate_window_s: float = 10.0
    max_requests_per_window: int = 120
    max_tracked_ips: int = 1024
    jpeg_quality: int = _CFG.hud_jpeg_quality
    _conn_lock: ClassVar[threading.Lock] = threading.Lock()
    _ip_conns: ClassVar[dict[str, int]] = {}
    _ip_requests: ClassVar[OrderedDict[str, deque[float]]] = OrderedDict()
    _active_streams: ClassVar[int] = 0

    def setup(self) -> None:
        """Apply socket timeout before handling client requests."""
        self.request.settimeout(5.0)
        super().setup()

    def log_message(self, _format: str, *_args: object) -> None:
        """Suppress noisy BaseHTTPRequestHandler stderr logging."""

    @classmethod
    def has_active_streams(cls) -> bool:
        """Return True when at least one /stream client is connected."""
        with cls._conn_lock:
            return cls._active_streams > 0

    @classmethod
    def reset_limits(cls) -> None:
        """Clear connection and request rate tracking tables (primarily for tests)."""
        with cls._conn_lock:
            cls._ip_conns.clear()
            cls._ip_requests.clear()
            cls._active_streams = 0

    def _send_common_headers(self) -> None:
        self.send_header("Content-Security-Policy", _CSP_HEADER)
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("X-Frame-Options", "DENY")
        self.send_header("X-Permitted-Cross-Domain-Policies", "none")
        self.send_header("Permissions-Policy", "camera=(), microphone=(), geolocation=()")
        self.send_header("Cross-Origin-Resource-Policy", "same-origin")
        self.send_header("Referrer-Policy", "no-referrer")
        self.send_header("Cache-Control", "no-store")

    def _is_authorized(self) -> bool:
        """Authenticate using HTTP headers only (Bearer or X-HUD-Token; never query params)."""
        if not self.auth_token:
            return True
        hdr = self.headers.get("Authorization", "")
        if hdr.startswith("Bearer ") and hmac.compare_digest(hdr[7:], self.auth_token):
            return True
        x_tok = self.headers.get("X-HUD-Token", "")
        return bool(x_tok) and hmac.compare_digest(x_tok, self.auth_token)

    @classmethod
    def _prune_expired_ips(cls, cutoff: float) -> None:
        """Evict idle client IPs whose most recent request precedes cutoff."""
        while cls._ip_requests:
            _, oldest_hits = next(iter(cls._ip_requests.items()))
            if oldest_hits and oldest_hits[-1] >= cutoff:
                break
            cls._ip_requests.popitem(last=False)

    def _acquire_ip_slot(self) -> bool:
        ip = self.client_address[0]
        now = time.monotonic()
        cutoff = now - self.rate_window_s
        with self._conn_lock:
            cur = self._ip_conns.get(ip, 0)
            if cur >= self.max_conns_per_ip:
                return False
            self._prune_expired_ips(cutoff)
            history = self._ip_requests.get(ip)
            if history is None:
                while len(self._ip_requests) >= self.max_tracked_ips:
                    self._ip_requests.popitem(last=False)
                history = deque()
                self._ip_requests[ip] = history
            else:
                self._ip_requests.move_to_end(ip)
            while history and history[0] < cutoff:
                history.popleft()
            if len(history) >= self.max_requests_per_window:
                return False
            history.append(now)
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

    def _send_payload(
        self,
        status: int,
        content_type: str,
        body: bytes,
        send_body: bool,
        extra_headers: dict[str, str] | None = None,
    ) -> None:
        self.send_response(status)
        self._send_common_headers()
        if extra_headers:
            for key, val in extra_headers.items():
                self.send_header(key, val)
        self.send_header("Content-Type", content_type)
        self.end_headers()
        if send_body:
            self.wfile.write(body)

    def _serve_stream(self, send_body: bool) -> None:
        self.send_response(HTTPStatus.OK)
        self._send_common_headers()
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.end_headers()
        if not send_body:
            return
        with self._conn_lock:
            type(self)._active_streams += 1
        try:
            while True:
                jpg = render_hud_jpeg(
                    min_interval_s=_CFG.hud_min_interval_s, jpeg_quality=self.jpeg_quality
                )
                if jpg:
                    self.wfile.write(
                        b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                        + str(len(jpg)).encode("ascii")
                        + b"\r\n\r\n"
                        + jpg
                        + b"\r\n"
                    )
                    self.wfile.flush()
                time.sleep(_CFG.hud_min_interval_s)
        except (BrokenPipeError, ConnectionResetError, TimeoutError, OSError):
            pass
        finally:
            with self._conn_lock:
                type(self)._active_streams = max(0, type(self)._active_streams - 1)

    def _serve_status(self, send_body: bool) -> None:
        snap = snapshot_state()
        payload = json.dumps(
            {
                "status": snap["status"],
                "reason": snap.get("reason", ""),
                "lighting_warning": snap.get("lighting_warning", ""),
                "err": round(float(snap["err"]), 2),
                "curvature_px": round(float(snap.get("curvature_px", 0.0)), 2),
                "confidence": snap["confidence"],
                "dist_cm": snap["dist"],
                "fault": snap["fault"],
                "pwm_l": snap["pwm_l"],
                "pwm_r": snap["pwm_r"],
                "connected": snap["connected"],
            }
        ).encode("utf-8")
        self._send_payload(HTTPStatus.OK, "application/json; charset=utf-8", payload, send_body)

    def _method_not_allowed(self) -> None:
        self._send_payload(
            HTTPStatus.METHOD_NOT_ALLOWED,
            "text/plain; charset=utf-8",
            b"Method Not Allowed",
            True,
            extra_headers={"Allow": "GET, HEAD"},
        )

    def do_POST(self) -> None:
        """Reject HTTP POST with 405 Method Not Allowed."""
        self._method_not_allowed()

    def do_PUT(self) -> None:
        """Reject HTTP PUT with 405 Method Not Allowed."""
        self._method_not_allowed()

    def do_DELETE(self) -> None:
        """Reject HTTP DELETE with 405 Method Not Allowed."""
        self._method_not_allowed()

    def do_PATCH(self) -> None:
        """Reject HTTP PATCH with 405 Method Not Allowed."""
        self._method_not_allowed()

    def do_OPTIONS(self) -> None:
        """Reject HTTP OPTIONS with 405 Method Not Allowed."""
        self._method_not_allowed()

    def do_HEAD(self) -> None:
        """Serve HTTP HEAD responses with security headers and empty body."""
        self._handle_get(send_body=False)

    def do_GET(self) -> None:
        """Serve HTTP GET telemetry, stylesheet, HTML view, or MJPEG stream."""
        self._handle_get(send_body=True)

    def _handle_get(self, send_body: bool) -> None:
        if not self._acquire_ip_slot():
            self._send_payload(
                HTTPStatus.TOO_MANY_REQUESTS,
                "text/plain; charset=utf-8",
                b"Too many concurrent connections or requests",
                send_body,
                extra_headers={"Retry-After": "1"},
            )
            return
        try:
            if not self._is_authorized():
                self._send_payload(
                    HTTPStatus.UNAUTHORIZED, "text/plain; charset=utf-8", b"Unauthorized", send_body
                )
                return
            path = urllib.parse.urlparse(self.path).path
            if path == "/stream":
                self._serve_stream(send_body)
            elif path == "/status.json":
                self._serve_status(send_body)
            elif path == "/hud.css":
                self._send_payload(HTTPStatus.OK, "text/css; charset=utf-8", _HUD_CSS, send_body)
            elif path in ("/", "/index.html"):
                self._send_payload(HTTPStatus.OK, "text/html; charset=utf-8", _HUD_HTML, send_body)
            else:
                self._send_payload(
                    HTTPStatus.NOT_FOUND, "text/plain; charset=utf-8", b"Not found", send_body
                )
        finally:
            self._release_ip_slot()


def _is_loopback_host(host: str) -> bool:
    if host == "localhost":
        return True
    try:
        return ipaddress.ip_address(host).is_loopback
    except ValueError:
        return False


def _configure_tls(srv: ThreadingHTTPServer, tls_cert: str | None, tls_key: str | None) -> bool:
    if not tls_cert and not tls_key:
        return False
    if not (tls_cert and tls_key):
        sys.exit("Both --hud-tls-cert and --hud-tls-key are required to enable HUD TLS.")
    cert_path = pathlib.Path(tls_cert)
    key_path = pathlib.Path(tls_key)
    if not cert_path.is_file() or not key_path.is_file():
        sys.exit("HUD TLS certificate or key file does not exist.")
    ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    ctx.minimum_version = ssl.TLSVersion.TLSv1_2
    ctx.load_cert_chain(certfile=str(cert_path), keyfile=str(key_path))
    srv.socket = ctx.wrap_socket(srv.socket, server_side=True)
    return True


def start_hud_server(
    port: int,
    host: str = _CFG.web_host,
    token: str | None = None,
    *,
    jpeg_quality: int = _CFG.hud_jpeg_quality,
    tls_cert: str | None = None,
    tls_key: str | None = None,
) -> ThreadingHTTPServer:
    """Start daemon HTTP/HTTPS HUD server; fails closed on non-loopback without token."""
    is_loopback = _is_loopback_host(host)
    if not is_loopback and not token:
        raise ValueError(
            f"Refusing to expose HUD on non-loopback host {host!r} without --hud-token / HUD_TOKEN."
        )
    HudHandler.auth_token = token
    HudHandler.jpeg_quality = max(_MIN_JPEG_Q, min(_MAX_JPEG_Q, int(jpeg_quality)))
    ThreadingHTTPServer.daemon_threads = True
    try:
        srv = ThreadingHTTPServer((host, port), HudHandler)
    except OSError as exc:
        sys.exit(f"Cannot bind HUD server on {host}:{port} ({exc})")

    use_tls = _configure_tls(srv, tls_cert, tls_key)
    if not is_loopback and not use_tls:
        LOG.warning(
            "HUD bound to non-loopback host %s over plain HTTP; use TLS or VPN on untrusted LANs.",
            host,
        )

    threading.Thread(target=srv.serve_forever, daemon=True).start()
    scheme = "https" if use_tls else "http"
    LOG.info(
        "Read-only HUD running on %s://%s:%d/ (auth=%s)",
        scheme,
        host,
        srv.server_address[1],
        "on" if token else "off",
    )
    return srv
