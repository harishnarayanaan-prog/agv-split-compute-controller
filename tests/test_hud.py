"""HTTP/HTTPS HUD rendering, header auth, rate-limit, TLS, and error-path tests."""

from __future__ import annotations

import json
import pathlib
import tempfile
import threading
import unittest
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer
from unittest import mock

import green_go
from helpers import make_tape_frame
from robot.hud import HudHandler, HudRenderCache, start_hud_server


class HudServerTests(unittest.TestCase):
    def tearDown(self) -> None:
        HudHandler.reset_limits()
        HudHandler.auth_token = None
        HudHandler.max_requests_per_window = 120
        HudHandler.max_tracked_ips = 1024

    def test_render_cache_and_missing_frame_handling(self) -> None:
        fresh_cache = HudRenderCache()
        self.assertIsNone(
            green_go.render(
                {
                    "frame": None,
                    "mask": None,
                    "err": 0.0,
                    "confidence": 0.0,
                    "status": "",
                    "reason": "",
                    "lighting_warning": "",
                    "dist": -1,
                    "fault": "OK",
                    "pwm_l": 0,
                    "pwm_r": 0,
                    "connected": False,
                },
                cache=fresh_cache,
            )
        )
        frame = make_tape_frame(green_go.W // 2)
        jpg_nomask = green_go.render(
            {
                "frame": frame,
                "mask": None,
                "err": 0.0,
                "confidence": 0.9,
                "status": "ON TAPE - FORWARD",
                "lighting_warning": "LOW CONFIDENCE",
                "dist": 85,
                "fault": "OK",
                "pwm_l": 150,
                "pwm_r": 150,
            },
            min_interval_s=0.0,
            cache=fresh_cache,
        )
        self.assertIsNotNone(jpg_nomask)
        assert jpg_nomask is not None
        self.assertTrue(jpg_nomask.startswith(b"\xff\xd8"))

        green_go.STATE["frame"] = frame
        jpg1 = green_go.render(min_interval_s=0.0, cache=fresh_cache)
        jpg2 = green_go.render(min_interval_s=60.0, cache=fresh_cache)
        self.assertEqual(jpg1, jpg2)

    def test_start_hud_server_security_and_tls_validation(self) -> None:
        with self.assertRaises(ValueError):
            start_hud_server(8080, host="0.0.0.0", token=None)

        with (
            mock.patch("robot.hud.ThreadingHTTPServer", side_effect=OSError("Address in use")),
            self.assertRaises(SystemExit),
        ):
            start_hud_server(8080, host="127.0.0.1")

        # Partial TLS args and missing cert files fail closed
        with self.assertRaises(SystemExit):
            start_hud_server(0, host="127.0.0.1", tls_cert="only_cert.pem")
        with tempfile.TemporaryDirectory() as tmpdir, self.assertRaises(SystemExit):
            start_hud_server(
                0,
                host="127.0.0.1",
                tls_cert=str(pathlib.Path(tmpdir) / "missing.crt"),
                tls_key=str(pathlib.Path(tmpdir) / "missing.key"),
            )

    def test_auth_headers_rejects_query_token_and_rate_limits(self) -> None:
        frame = make_tape_frame(green_go.W // 2)
        found, err, mask, conf = green_go.find_tape_detailed(frame)
        self.assertTrue(found)
        green_go.STATE.update(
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
        HudHandler.reset_limits()
        HudHandler.auth_token = test_tok
        ThreadingHTTPServer.daemon_threads = True
        srv = ThreadingHTTPServer(("127.0.0.1", 0), HudHandler)
        port = srv.server_address[1]
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        try:
            with self.assertRaises(urllib.error.HTTPError) as unauth:
                urllib.request.urlopen(f"http://127.0.0.1:{port}/status.json", timeout=3)
            self.assertEqual(unauth.exception.code, 401)
            unauth.exception.close()

            with self.assertRaises(urllib.error.HTTPError) as qtok:
                urllib.request.urlopen(f"http://127.0.0.1:{port}/?token={test_tok}", timeout=3)
            self.assertEqual(qtok.exception.code, 401)
            qtok.exception.close()

            bearer = {"Authorization": f"Bearer {test_tok}"}
            with urllib.request.urlopen(
                urllib.request.Request(f"http://127.0.0.1:{port}/status.json", headers=bearer),
                timeout=3,
            ) as resp:
                self.assertEqual(resp.status, 200)
                self.assertEqual(resp.headers.get("X-Content-Type-Options"), "nosniff")
                self.assertEqual(resp.headers.get("X-Frame-Options"), "DENY")
                data = json.loads(resp.read().decode("utf-8"))
                self.assertEqual(data["dist_cm"], 85)

            hdr_auth = {"X-HUD-Token": test_tok}
            with urllib.request.urlopen(
                urllib.request.Request(f"http://127.0.0.1:{port}/", headers=hdr_auth), timeout=3
            ) as resp:
                self.assertEqual(resp.status, 200)
                self.assertIn("style-src 'self'", resp.headers.get("Content-Security-Policy", ""))

            with urllib.request.urlopen(
                urllib.request.Request(f"http://127.0.0.1:{port}/hud.css", headers=hdr_auth),
                timeout=3,
            ) as resp:
                self.assertEqual(resp.status, 200)
                self.assertIn("max-width:960px", resp.read().decode("utf-8"))

            with urllib.request.urlopen(
                urllib.request.Request(f"http://127.0.0.1:{port}/stream", headers=hdr_auth),
                timeout=3,
            ) as resp:
                self.assertIn(b"Content-Type: image/jpeg", resp.read(4096))

            head_req = urllib.request.Request(
                f"http://127.0.0.1:{port}/status.json", headers=hdr_auth, method="HEAD"
            )
            with urllib.request.urlopen(head_req, timeout=3) as resp:
                self.assertEqual(resp.status, 200)
                self.assertEqual(resp.read(), b"")

            for method in ("POST", "PUT", "DELETE", "PATCH", "OPTIONS"):
                req_bad = urllib.request.Request(
                    f"http://127.0.0.1:{port}/status.json",
                    headers=hdr_auth,
                    data=b"{}",
                    method=method,
                )
                with self.assertRaises(urllib.error.HTTPError) as err_405:
                    urllib.request.urlopen(req_bad, timeout=3)
                self.assertEqual(err_405.exception.code, 405)
                err_405.exception.close()

            with self.assertRaises(urllib.error.HTTPError) as err_404:
                urllib.request.urlopen(
                    urllib.request.Request(f"http://127.0.0.1:{port}/missing", headers=hdr_auth),
                    timeout=3,
                )
            self.assertEqual(err_404.exception.code, 404)
            err_404.exception.close()

            # Sliding-window expiry pruning + bounded IP eviction check
            stale_ts = __import__("time").monotonic() - 100.0
            fresh_ts = __import__("time").monotonic()
            HudHandler._ip_requests.clear()
            HudHandler._ip_requests["10.0.0.1"] = __import__("collections").deque([stale_ts])
            HudHandler._ip_requests["10.0.0.2"] = __import__("collections").deque([fresh_ts])
            HudHandler.max_tracked_ips = 2
            HudHandler.max_requests_per_window = 10
            with urllib.request.urlopen(
                urllib.request.Request(f"http://127.0.0.1:{port}/status.json", headers=hdr_auth),
                timeout=3,
            ) as resp:
                self.assertEqual(resp.status, 200)
            self.assertNotIn("10.0.0.1", HudHandler._ip_requests)
            self.assertIn("10.0.0.2", HudHandler._ip_requests)

            HudHandler.max_requests_per_window = 1
            with self.assertRaises(urllib.error.HTTPError) as err_rl:
                urllib.request.urlopen(
                    urllib.request.Request(
                        f"http://127.0.0.1:{port}/status.json", headers=hdr_auth
                    ),
                    timeout=3,
                )
            self.assertEqual(err_rl.exception.code, 429)
            err_rl.exception.close()
        finally:
            srv.shutdown()
            srv.server_close()


if __name__ == "__main__":
    unittest.main()
