# Security Policy

## Supported Versions

| Branch | Supported |
| ------ | --------- |
| `main` | Yes       |

## Scope Notes

- **Diagnostic HUD (`:8080`)**: Intended strictly for **trusted local networks**. Binds to `127.0.0.1` by default, accepts `GET`/`HEAD` only (`405` otherwise), exposes zero motor-control endpoints, and requires `HUD_TOKEN` / `--hud-token` when bound to non-loopback addresses.
- **Ultrasonic Safety Stop**: The HC-SR04 `< 20 cm` obstacle stop and `500 ms` watchdog are **demo-grade educational safeguards**, not a certified industrial safety system.

## Threat Model & Mitigations

| Attack Surface | Risk | Mitigation Implemented |
| -------------- | ---- | ---------------------- |
| **Pi Diagnostic HTTP HUD (`:8080`)** | Unauthorized LAN access or connection exhaustion | Loopback default, `GET`/`HEAD` only, `hmac.compare_digest` token auth, `4`-conn-per-IP `429` limit, `5.0 s` socket timeout, strict CSP, zero control routes |
| **USB Serial Protocol (`115200` baud)** | Split frames, malformed packets, Pi hang | Line-buffered `\n` framing, regex bounds, repeated-error safe stop, Arduino `parseStrictLong`, `±175` PWM cap, `1..500 ms` watchdog, `ERR,OVERFLOW` flush |
| **HC-SR04 Sensor Disconnect** | Missing echoes failing open | `pulseIn == 0` returns `-1`; `3` consecutive `-1` reads latch `FAULT_SENSOR` until explicit `R` reset passes a healthy ping |
| **CLI & Path Arguments** | Arbitrary device paths or traversal | `validate_camera_source`, `validate_serial_port`, and `validate_log_path` reject `..`, shell metacharacters, and unsafe URLs |
| **Supply Chain & Secrets** | Vulnerable dependencies or leaked tokens | Exact pins in `pi/requirements.txt`, `pip-audit --strict`, `bandit`, `CodeQL`, Dependabot, and `.gitignore` coverage for `.env`/keys |

## Reporting a Vulnerability

Please report security issues privately using **GitHub Private Vulnerability Reporting** (`Security` → `Advisories` → `Report a vulnerability`) on `https://github.com/harishnarayanaan-prog/agv-split-compute-controller`.
