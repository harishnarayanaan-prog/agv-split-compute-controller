# Split-Compute 4WD Green-Line AGV Controller

[![CI](https://github.com/harishnarayanaan-prog/agv-split-compute-controller/actions/workflows/ci.yml/badge.svg)](https://github.com/harishnarayanaan-prog/agv-split-compute-controller/actions/workflows/ci.yml)
[![CodeQL](https://github.com/harishnarayanaan-prog/agv-split-compute-controller/actions/workflows/codeql.yml/badge.svg)](https://github.com/harishnarayanaan-prog/agv-split-compute-controller/actions/workflows/codeql.yml)
[![Coverage](https://harishnarayanaan-prog.github.io/agv-split-compute-controller/coverage.svg)](docs/BENCHMARKS.md)
[![License: MIT](https://img.shields.io/badge/License-MIT-emerald.svg)](LICENSE)

> **Live Web Simulator (Client-Side Simulation Only):** https://harishnarayanaan-prog.github.io/agv-split-compute-controller/  
> **Container / Deploy Targets:** Non-root SHA-pinned Nginx (`web/Dockerfile`), Vercel (`vercel.json`), and Cloud Run workflow ([docs/DEPLOY.md](docs/DEPLOY.md)).

![Assembled 4WD robot hardware showing chassis, Logitech C270 webcam, L298N driver, 3S 18650 battery pack, Raspberry Pi 4, Arduino Uno, HC-SR04 ultrasonic sensor, and green tape track](docs/images/assembled-hardware.jpg)

---

## What & Why

A split-compute **4WD Green-Line Autonomous Guided Vehicle (AGV)** that separates high-level OpenCV lookahead vision (**Raspberry Pi 4**) from deterministic real-time motor safety (**Arduino Uno**) over `115200`-baud USB serial:

- **Vision over bottom IR arrays**: Front-mounted Logitech C270 (`320x240 @ 30 FPS`, `BUFFERSIZE=1`, `v4l2-ctl` exposure lock) tracks `y = 90..240` in HSV space with largest-component filtering and dual-band (`0.6` near / `0.4` far) curvature estimation.
- **Deterministic hardware isolation**: Arduino Uno ([`safety_controller.h`](arduino/robot_slave/safety_controller.h)) enforces a `500 ms` motion watchdog, `±175` PWM cap, `-1` sonar fault stop, and `< 20 cm` 2-hit lockout latch requiring explicit `R`.
- **Smooth open-loop control**: `decide()` ([`decision.py`](pi/robot/decision.py)) runs P or opt-in PID (`--controller pid`) with slew-limited reversals and opt-in `--curve-slowdown`, `--approach-slowdown`, and `--recover-lost`.

---

## Architecture (`Sense -> Think -> Act`)

![Split-compute Sense-Think-Act architecture linking Logitech C270 and HC-SR04 sensors through Raspberry Pi 4 VisionTracker and decide() over 115200-baud serial to Arduino Uno safety latches and L298N 4WD motors](docs/images/architecture.svg)

---

## Benchmarks & Known Limitations

- **Synthetic host compute** (`tests/benchmark.py --iterations 500`, `Windows-11-10.0.26300-SP0 | Python 3.14.3`): Vision ROI detection averages **`1.140 ms`** (`3.42%` of `33.33 ms`) and HUD JPEG encoding averages **`1.017 ms`** (`3.05%`); **Vision + HUD combined** is **`2.157 ms`** (**`6.47%`** of a `30 FPS` frame budget).
- **Physical Raspberry Pi 4 hardware benchmarks** (`./scripts/bench_pi.sh`): **Pending hardware measurement on the physical robot** (`~50–130 ms` expected UVC capture pipeline latency; remove L298N `5 V` jumper on `3S 18650` and tune `--controller pid` gains on track).
- Forward HC-SR04 cannot detect obstacles below its acoustic cone or side collisions during pivots.

---

## Security & Accessibility Highlights

- **Security ([SECURITY.md](SECURITY.md))**: Loopback HUD default (`127.0.0.1:8080`), header-only token auth (`hmac.compare_digest`), optional TLSv1.2+, bounded sliding-window rate limiting, log/path sanitization, hash-pinned `pi/requirements.txt`, CycloneDX [`sbom.cdx.json`](sbom.cdx.json), Dependabot, `bandit`, `pip-audit`, and `CodeQL`.
- **Accessibility**: Semantic landmarks, single `h1`, skip link, `44 px` touch targets, `:focus-visible`, `@media (forced-colors: active)`, `320 px` mobile reflow, `R` reset shortcut + canvas `aria-describedby` readout, `<track>` captions, and `0` Playwright + axe WCAG 2.2 AA violations.

---

## Quick Run & Test Summary

```bash
python3 -m venv .venv && source .venv/bin/activate
pip install --require-hashes -r pi/requirements.txt
chmod +x pi/cam_setup.sh && ./pi/cam_setup.sh
python3 pi/green_go.py --camera 0
```

- **Camera Pixel Format (`--pixel-format auto`, `--fps 30`, `--buffer-size 1`)**: Requests **`YUYV`** when **`--no-hud`** is passed (lowest Pi CPU decode load) and **`MJPG`** when the diagnostic HUD server is enabled.
- **Verification**: **`27` Python pytest** checks across `test_cli_and_loop.py`, `test_config.py`, `test_decision.py`, `test_hud.py`, `test_js_parity.py`, `test_serial_link.py`, `test_vision.py`, and `test_web_accessibility.py` (**`95.85%` branch + line coverage**), **`5` JS unit tests** (`npm run test:js`), **`2` Playwright + axe E2E tests** (`npm run test:e2e`), and **`7` Arduino C++ scenarios** + `cppcheck` (`0` warnings).

---

## Documentation Index

[**Hardware Reference**](docs/HARDWARE_A_TO_Z.md) | [**Architecture**](docs/ARCHITECTURE.md) | [**Algorithms**](docs/ALGORITHMS.md) | [**Benchmarks & Checks**](docs/BENCHMARKS.md) | [**Comparison**](docs/NOVELTY_AND_COMPARISON.md) | [**Deployment**](docs/DEPLOY.md) | [**Changelog**](CHANGELOG.md) | [**Contributing**](CONTRIBUTING.md)
