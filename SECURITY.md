# Security Policy

## Supported Versions

| Branch | Supported |
| ------ | --------- |
| `main` | Yes       |

## Scope Notes

- **Diagnostic HUD (`:8080`)**: Intended strictly for **trusted local networks**. Binds to `127.0.0.1` by default, accepts `GET`/`HEAD` only (`405` otherwise), exposes zero motor-control endpoints, fails closed without `HUD_TOKEN` / `--hud-token` on non-loopback hosts, and supports TLS (`--hud-tls-cert` + `--hud-tls-key`). **Plain-HTTP Risk on LAN**: When `--hud-tls-cert` and `--hud-tls-key` are omitted on a non-loopback `--hud-host`, `HUD_TOKEN` headers, `/status.json` telemetry, and `/stream` MJPEG frames traverse the network in **cleartext** HTTP and can be intercepted on shared or untrusted Wi-Fi/LAN segments; enable TLS certificates (`--hud-tls-cert` + `--hud-tls-key`) or tunnel `:8080` over SSH outside trusted lab VLANs.
- **Ultrasonic Safety Stop**: The HC-SR04 `< 20 cm` obstacle stop and `500 ms` watchdog are **demo-grade educational safeguards**, not a certified industrial safety system.

## Threat Model & Mitigations

| Attack Surface | Risk | Mitigation Implemented |
| -------------- | ---- | ---------------------- |
| **Pi Diagnostic HUD (`:8080`)** | Unauthorized LAN access, token leakage in URL logs, or request floods | Loopback default, header-only auth (`Authorization: Bearer` or `X-HUD-Token`; query `?token=` rejected), `hmac.compare_digest`, optional TLSv1.2+ (`--hud-tls-cert`/`--hud-tls-key`), bounded sliding-window rate limit + `8`-conn/IP cap (`429 Retry-After: 1`), strict CSP (`script-src 'none'`), `nosniff`, `no-store` |
| **USB Serial Protocol (`115200` baud)** | Split frames, malformed packets, Pi hang | Line-buffered `\n` framing, regex bounds, repeated-error safe stop (`SERIAL_PARSE_ERROR`), C++ `parseStrictLong`, `±175` PWM cap, `1..500 ms` watchdog, `ERR,OVERFLOW` flush |
| **HC-SR04 Sensor Disconnect** | Missing echoes failing open | `pulseIn == 0` returns `-1`; `3` consecutive `-1` reads latch `FAULT_SENSOR` until explicit `R` reset passes a healthy ping |
| **CLI & Path Arguments** | Arbitrary device paths or traversal | `validate_camera_source`, `validate_serial_port`, and `validate_log_path` reject `..`, shell metacharacters, and unsafe URLs |
| **Supply Chain & Containers** | Vulnerable packages or unpinned CI images | Exact pins in `pi/requirements.txt` & `web/Dockerfile` (`sha256`), SHA-pinned GitHub Actions, `pip-audit --strict`, `bandit`, `CodeQL` (`python`, `javascript-typescript`, `cpp`, `actions`), Dependabot |

## Reporting a Vulnerability

Please report security issues privately using **GitHub Private Vulnerability Reporting** (`Security` -> `Advisories` -> `Report a vulnerability`) on `https://github.com/harishnarayanaan-prog/agv-split-compute-controller`.
