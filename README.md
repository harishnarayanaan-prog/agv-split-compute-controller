# Split-Compute 4WD Green-Line AGV Controller

[![CI](https://github.com/harishnarayanaan-prog/agv-split-compute-controller/actions/workflows/ci.yml/badge.svg)](https://github.com/harishnarayanaan-prog/agv-split-compute-controller/actions/workflows/ci.yml)
[![CodeQL](https://github.com/harishnarayanaan-prog/agv-split-compute-controller/actions/workflows/codeql.yml/badge.svg)](https://github.com/harishnarayanaan-prog/agv-split-compute-controller/actions/workflows/codeql.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-emerald.svg)](LICENSE)

> **Live Web Simulator (Client-Side Simulation — Not Physical Hardware Control):** https://harishnarayanaan-prog.github.io/agv-split-compute-controller/  
> **Container / Vercel Ready:** `web/Dockerfile` (SHA-pinned non-root Nginx), `vercel.json`, and Cloud Run deployment workflow (see [docs/DEPLOY.md](docs/DEPLOY.md))

![Assembled 4WD robot hardware — chassis, Logitech C270 webcam, L298N driver, 3S 18650 battery, Raspberry Pi 4, Arduino Uno, HC-SR04, and green tape](docs/images/assembled-hardware.jpg)

---

## Chosen Vertical

Embedded Autonomous Robotics & Physical Safety Systems — a split-compute **4WD Green-Line Autonomous Guided Vehicle (AGV)** pairing high-level OpenCV lookahead vision on a Raspberry Pi 4 with deterministic real-time motor and ultrasonic fail-safes on an Arduino Uno.

---

## Approach and Logic

| Challenge | Engineering Solution |
| --------- | -------------------- |
| **Bottom IR arrays fail on glare/colored tape** and miss bends | Front-mounted **Logitech C270 webcam** running low-latency ROI OpenCV HSV segmentation (`y = 90..240`, `30 FPS`, `BUFFERSIZE = 1`), largest-component centroid filtering, and weighted dual-band lookahead (`0.6` near + `0.4` far) with `v4l2-ctl` exposure lock. |
| **Linux stalls or unplugged sonar create runaway risk** | **Split-compute isolation**: `5 V` Pi bank + `3S 18650` motor rail with shared `GND`; **Arduino Uno** (`arduino/robot_slave/safety_controller.{h,cpp}`) enforces a **`500 ms` pulse watchdog**, **`-1` sonar fault stop**, and **latched lockout** until explicit `R`. |
| **Overshoot on sharp bends & skid-steer gear shock** | Enum-typed `decide(DecisionContext)` engine with opt-in **`--curve-slowdown`**, **`--approach-slowdown`**, **`--controller pid`**, **`--recover-lost`**, slew-limited reversals, and `MAX_PWM = 175`. |

---

## How It Works

Architecture diagrams and math details live in [**docs/ARCHITECTURE.md**](docs/ARCHITECTURE.md) and [**docs/ALGORITHMS.md**](docs/ALGORITHMS.md):

1. **Sense**: Logitech C270 captures `320x240` frames (`--fps 30`, `--buffer-size 1`, `YUYV` local / `MJPG` stream via `--pixel-format auto`); HC-SR04 polls forward distance every `60 ms`, smoothed on the Pi by `UltrasonicFilter` (median `N=5` + `3 cm` hysteresis).
2. **Think**: `VisionTracker` (`pi/robot/vision.py`) processes only `y = 90..240` in pre-allocated NumPy buffers, computes error + curvature (`far_cx - near_cx`), and flags `LOW CONFIDENCE` lighting; pure `decide()` (`pi/robot/decision.py`) checks safety barriers before steering and attaches a human-readable `reason`.
3. **Act**: `Uno` (`pi/robot/serial_link.py`) enforces `P`/`PONG` handshakes, line-buffered `\n` parsing, and clamped `M,<left>,<right>,<ms>` pulses (`±175`, `1..500 ms`) over `115200`-baud serial.

---

## Assumptions

- Flat indoor floor with matte green tape (`~35 mm`) under controlled indoor lighting (`pi/cam_setup.sh` locks C270 exposure).
- `:8080` diagnostic HUD binds to `127.0.0.1` by default for trusted local inspection (non-loopback binding requires `--hud-token` / `HUD_TOKEN`, with optional `--hud-tls-cert` + `--hud-tls-key`).
- HC-SR04 `< 20 cm` stop is **demo-grade** and cannot detect low obstacles below its acoustic cone.
- Open-loop 4WD drive has no wheel encoders; `MAX_PWM = 175` limits RMS voltage on `6 V` BO motors.
- Synthetic benchmark latency (`1.949 ms` combined vision + HUD at `5.85%` of a `30 FPS` frame budget) was measured on Windows 11 AMD64; physical Pi 4 end-to-end camera capture (`~50–130 ms` theoretical USB pipeline) and track metrics await `./scripts/bench_pi.sh`.

---

## Security

See [**SECURITY.md**](SECURITY.md): loopback default, header-only auth (`Authorization: Bearer` / `X-HUD-Token`; `?token=` rejected), `hmac.compare_digest`, optional TLSv1.2+, bounded per-IP sliding-window `429` rate limit, zero control routes, `nosniff`/`no-store`/CSP headers, path & serial validators, SHA-pinned CI actions & container base image, `pip-audit`, `bandit`, and `CodeQL` (`python`, `javascript-typescript`, `cpp`, `actions`).

---

## Testing & Verification

- **Python (`tests/test_*.py`, `>= 95%` branch coverage)**: `27` unit, golden-master (`tests/generate_golden.py`), Hypothesis fuzz, HUD auth/rate-limit/TLS, serial split-packet, **Python-to-JS simulator parity** (`tests/test_js_parity.py`), and HTML/CSS accessibility (`tests/test_web_accessibility.py`) checks.
- **Arduino C++**: `clang-format` + `cppcheck` (`0` warnings) + `7/7` host-compiled firmware safety scenarios in CI.

```bash
python3 -m pytest tests --cov=pi/robot --cov-report=term-missing -v
ruff check pi tests tools
mypy pi
bandit -r pi -c pyproject.toml
pip-audit -r pi/requirements.txt --strict
python3 tests/benchmark.py --iterations 500 --fixture tests/fixtures/sample_track.png
```

---

## Accessibility

Semantic `header`/`nav`/`main`/`footer` landmarks, single `h1`, skip link, `44 px` touch targets, `:focus-visible` outlines, `prefers-reduced-motion`, `aria-live="polite"` simulator state readouts, dark/light `>= 4.5:1` contrast, and `<track>` captions ([tests/test_web_accessibility.py](tests/test_web_accessibility.py)).

---

## Run Options

```bash
python3 -m venv .venv && source .venv/bin/activate
pip install -r pi/requirements.txt
chmod +x pi/cam_setup.sh && ./pi/cam_setup.sh
python3 pi/green_go.py --camera 0
```

| Flag / Tool | Default | Purpose |
| ----------- | ------- | ------- |
| `--fps` / `--buffer-size` | `30` / `1` | Camera FPS lock and 1-frame capture buffer |
| `--pixel-format` | `auto` | `YUYV` with `--no-hud` (low CPU) or `MJPG` with HUD |
| `--no-hud` | off | Run headless vision + serial without HTTP HUD server |
| `--hud-host` / `--hud-port` | `127.0.0.1` / `8080` | HUD bind host and port |
| `--hud-token` / `HUD_TOKEN` | unset | Header auth token (`Authorization: Bearer` / `X-HUD-Token`) |
| `--hud-tls-cert` / `--hud-tls-key` | unset | Enable HTTPS TLSv1.2+ on diagnostic HUD |
| `--controller` | `p` | `p` (default) or opt-in `pid` (`--kp`, `--ki`, `--kd`) |
| `--approach-slowdown` / `--curve-slowdown` / `--recover-lost` | off | Opt-in contextual speed scaling and brief lost-line recovery |
| `--telemetry-log` | unset | Safe `.jsonl` path summarized by `tools/analyze_run.py` |
| `tools/calibrate_hsv.py` | — | Suggest HSV bounds from sample tape/background images |

---

## Documentation Index

[**Hardware Reference**](docs/HARDWARE_A_TO_Z.md) | [**Architecture**](docs/ARCHITECTURE.md) | [**Algorithms**](docs/ALGORITHMS.md) | [**Benchmarks & Checks**](docs/BENCHMARKS.md) | [**Comparison**](docs/NOVELTY_AND_COMPARISON.md) | [**Deployment**](docs/DEPLOY.md) | [**Changelog**](CHANGELOG.md) | [**Contributing**](CONTRIBUTING.md)

---

## Known Limitations

- Single forward HC-SR04 cannot detect low floor obstacles below its beam or side collisions during pivots.
- `arduino/robot_slave/robot_slave.ino` blocks all `M` commands while fault-latched until `R` passes a `>= 20 cm` ping.
- Remove the L298N onboard `5 V` regulator jumper when running `3S 18650` (`~12.6 V` peak) and validate hardware PID gains on the physical track with [`scripts/bench_pi.sh`](scripts/bench_pi.sh).
