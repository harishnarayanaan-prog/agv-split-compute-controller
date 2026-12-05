# Split-Compute 4WD Green-Line AGV Controller

[![CI](https://github.com/harishnarayanaan-prog/agv-split-compute-controller/actions/workflows/ci.yml/badge.svg)](https://github.com/harishnarayanaan-prog/agv-split-compute-controller/actions/workflows/ci.yml)
[![CodeQL](https://github.com/harishnarayanaan-prog/agv-split-compute-controller/actions/workflows/codeql.yml/badge.svg)](https://github.com/harishnarayanaan-prog/agv-split-compute-controller/actions/workflows/codeql.yml)
[![Coverage](https://harishnarayanaan-prog.github.io/agv-split-compute-controller/coverage.svg)](docs/BENCHMARKS.md)
[![License: MIT](https://img.shields.io/badge/License-MIT-emerald.svg)](LICENSE)

> **Live Web Simulator (Client-Side Simulation Only):** https://harishnarayanaan-prog.github.io/agv-split-compute-controller/  
> **Deploy Targets:** Non-root Nginx container (`web/Dockerfile`), Vercel (`vercel.json`), Cloud Run, and Raspberry Pi ([docs/DEPLOY.md](docs/DEPLOY.md)).

![Assembled 4WD robot hardware showing chassis, Logitech C270 webcam, L298N driver, 3S 18650 battery pack, Raspberry Pi 4, Arduino Uno, HC-SR04 ultrasonic sensor, and green tape track](docs/images/assembled-hardware.jpg)

---

## Problem Statement & Chosen Vertical

**Vertical:** Embedded Autonomous Robotics & Physical Safety Systems — a split-compute **4WD Green-Line Autonomous Guided Vehicle (AGV)** that pairs high-bandwidth OpenCV vision on a **Raspberry Pi 4** with deterministic hardware safety on an **Arduino Uno** (`115200`-baud USB serial):

| Challenge | Engineering Solution |
| --------- | -------------------- |
| **Bottom IR arrays fail on glare or bends** | Front Logitech C270 (`320x240 @ 30 FPS`, `BUFFERSIZE=1`, `v4l2-ctl` exposure lock) tracks HSV green in `y = 90..240` with largest-component filtering and dual-band error (`0.6` near + `0.4` far). |
| **OS stalls or unplugged sonar create runaway risk** | Arduino Uno ([`safety_controller.h`](arduino/robot_slave/safety_controller.h)) enforces a **`500 ms` pulse watchdog**, **`±175` PWM cap**, **`-1` sonar fault stop**, and **`< 20 cm` 2-hit lockout** until explicit `R`. |
| **Curve overshoot & skid-steer shock** | Pure `decide()` ([`decision.py`](pi/robot/decision.py)) runs P or opt-in PID (`--controller pid`), slew-limited reversals, and opt-in `--curve-slowdown`, `--approach-slowdown`, and `--recover-lost`. |

---

## Architecture (`Sense -> Think -> Act`)

![Split-compute Sense-Think-Act architecture linking Logitech C270 and HC-SR04 sensors through Raspberry Pi 4 VisionTracker and decide() over 115200-baud serial to Arduino Uno safety latches and L298N 4WD motors](docs/images/architecture.svg)

---

## Results & Verified Metrics

- **Synthetic Compute Benchmark** (`python tests/benchmark.py --iterations 500 --fixture tests/fixtures/sample_track.png` on `Windows-11-10.0.26300-SP0 | Python 3.14.3`):
  - **Vision ROI (`VisionTracker.detect`)**: `mean = 0.941 ms` (`p50 = 0.864`, `p95 = 1.363`, `p99 = 2.349 ms`, **`2.82%`** of `33.33 ms`)
  - **HUD JPEG (`render_hud_jpeg`)**: `mean = 0.947 ms` (`p50 = 0.860`, `p95 = 1.391`, `p99 = 2.143 ms`, **`2.84%`** of `33.33 ms`)
  - **Vision + HUD Combined**: **`1.888 ms`** (**`5.66%`** of the `30 FPS` frame budget, `max_centroid_err = 0.00 px`)
- **Automated Verification (`27` Python pytest + `5` JS unit + `2` Playwright E2E + `7` C++ scenarios)**: **`95.75%`** Python branch + line coverage, `0` `ruff`/`mypy --strict`/`bandit`/`vulture`/`cppcheck`/`eslint`/`prettier`/link errors, `radon cc <= 10`, `0` Playwright + axe WCAG 2.2 AA violations (desktop + `320 px` reflow), `0` CVEs (`pip-audit --require-hashes --strict`), and `284 / 521` (`54.5%`) `mutmut` killed on the `control.py`/`decision.py` subset in Linux CI (`47476353676`).

| Check Suite | Observed Result | Scope |
| ----------- | --------------- | ----- |
| `pytest --cov=pi/robot` | `27 passed`, `95.75%` branch + line | `test_{cli_and_loop,config,decision,hud,js_parity,serial_link,vision,web_accessibility}.py` |
| `npm run test:js` / `test:e2e` | `5 passed` JS + `2 passed` Playwright/axe | `tests/js/app.test.mjs`, `tests/e2e/simulator.spec.mjs` (`0` WCAG 2.2 AA violations) |
| Firmware CI (`g++` / `cppcheck`) | `7/7 passed`, `0` warnings | `arduino/robot_slave/safety_controller.{h,cpp}`, `robot_slave.ino`, `tests/test_arduino_firmware.cpp` |

---

## How to Run

On x86/CI use `pi/requirements.txt` directly; on a Raspberry Pi 4 generate ARM wheel hashes on-device first ([docs/DEPLOY.md](docs/DEPLOY.md#raspberry-pi-install-arm-hash-pinned-wheels)):

```bash
python3 -m venv .venv && source .venv/bin/activate
./scripts/gen_pi_hashes.sh && pip install --require-hashes -r pi/requirements.txt
chmod +x pi/cam_setup.sh && ./pi/cam_setup.sh
python3 pi/green_go.py --camera 0
```

- **Pixel format (`--pixel-format auto`)**: selects raw **`YUYV`** with `--no-hud` and camera **`MJPG`** when the diagnostic HUD is active (`--fps 30 --buffer-size 1`).
- **HUD security ([SECURITY.md](SECURITY.md))**: binds `127.0.0.1:8080` by default; non-loopback `--hud-host` requires `--hud-token`/`HUD_TOKEN`, expires idle rate-limit entries (`120` req/`10 s`), and needs `--hud-tls-cert`/`--hud-tls-key` to avoid cleartext HTTP on LANs.

---

## Honest Limitations

- **Physical Raspberry Pi 4 benchmarks pending**: `./scripts/bench_pi.sh` has not yet been executed on physical Pi 4 hardware (`~50–130 ms` expected UVC capture latency); remove the L298N `5 V` jumper for `3S 18650` (`~12.6 V`) and validate `--controller pid` gains on the physical track.
- Single forward HC-SR04 cannot detect low obstacles below its cone or side collisions during pivots.

---

## Documentation Index

[**Design Decisions**](docs/DESIGN_DECISIONS.md) | [**Architecture**](docs/ARCHITECTURE.md) | [**Benchmarks**](docs/BENCHMARKS.md) | [**Algorithms**](docs/ALGORITHMS.md) | [**Hardware Reference**](docs/HARDWARE_A_TO_Z.md) | [**Comparison**](docs/NOVELTY_AND_COMPARISON.md) | [**Deployment & Pi Install**](docs/DEPLOY.md) | [**Security**](SECURITY.md) | [**Changelog**](CHANGELOG.md)
