# Split-Compute 4WD Green-Line AGV Controller

[![CI](https://github.com/harishnarayanaan-prog/agv-split-compute-controller/actions/workflows/ci.yml/badge.svg)](https://github.com/harishnarayanaan-prog/agv-split-compute-controller/actions/workflows/ci.yml)
[![CodeQL](https://github.com/harishnarayanaan-prog/agv-split-compute-controller/actions/workflows/codeql.yml/badge.svg)](https://github.com/harishnarayanaan-prog/agv-split-compute-controller/actions/workflows/codeql.yml)
[![Coverage](https://img.shields.io/badge/coverage-94%25-brightgreen)](docs/BENCHMARKS.md)
[![License: MIT](https://img.shields.io/badge/License-MIT-emerald.svg)](LICENSE)

> **Interactive Browser Simulator (Client-Side Simulation — Not Physical Hardware Control):** https://harishnarayanaan-prog.github.io/agv-split-compute-controller/  
> **Cloud Run / Vercel Ready:** `web/Dockerfile`, `vercel.json` (`outputDirectory: web`), and `.github/workflows/deploy-cloudrun.yml` included (see [docs/DEPLOY.md](docs/DEPLOY.md))

![Assembled 4WD robot hardware — chassis, Logitech C270 webcam, L298N driver, 3S 18650 battery, Raspberry Pi 4, Arduino Uno, HC-SR04, and green tape](docs/images/assembled-hardware.jpg)

---

## Chosen Vertical

Embedded Autonomous Robotics & Physical Safety Systems — a split-compute **4WD Green-Line Autonomous Guided Vehicle (AGV)** pairing high-level OpenCV lookahead vision on a Raspberry Pi 4 with deterministic real-time motor and ultrasonic fail-safes on an Arduino Uno.

---

## Approach and Logic

| Challenge | Engineering Solution |
| --------- | -------------------- |
| **Bottom IR arrays fail on colored floor tape & glossy glare** and lack curve preview | Front-mounted **Logitech C270 webcam** running ROI OpenCV HSV segmentation (`y = 90..240`), largest-component centroid filtering, and dual-band error (`0.6` near + `0.4` far) with `v4l2-ctl` exposure lock. |
| **Linux/Python stalls or unplugged sonar cause runaway risks** | **Split-compute isolation**: `5 V` Pi bank + `3S 18650` motor rail with common `GND`; **Arduino Uno** enforces a **`500 ms` pulse watchdog**, **`-1` sonar timeout fault**, and **latched obstacle/sensor lockout** until explicit `R` reset. |
| **Overshoot on bends & gear shock during skid-steer turns** | Explainable `decide()` context engine with opt-in **`--curve-slowdown`**, **`--approach-slowdown`**, **`--controller pid`**, slew-limited direction reversals, and `MAX_PWM = 175`. |

---

## How It Works

The full mathematical pipeline and `Sense -> Think -> Act` architecture are documented in [**docs/ALGORITHMS.md**](docs/ALGORITHMS.md) and [**docs/ARCHITECTURE.md**](docs/ARCHITECTURE.md):

1. **Sense**: Logitech C270 streams `320×240` MJPG frames (`pi/robot/main.py`); HC-SR04 polls forward range every `60 ms` (`arduino/robot_slave/robot_slave.ino`), smoothed on the Pi via `UltrasonicFilter` (median of `N=5` + `3 cm` hysteresis).
2. **Think**: `VisionTracker` (`pi/robot/vision.py`) blurs ROI (`y=90..240`), thresholds HSV (`GREEN_LO=[35,55,45]`, `GREEN_HI=[95,255,255]`), cleans noise via `OPEN`/`CLOSE`, computes weighted error + curvature preview (`far_cx - near_cx`), and emits `LOW CONFIDENCE` lighting warnings. Pure `decide(DecisionContext)` (`pi/robot/decision.py`) checks safety barriers before steering and attaches a readable `reason` string.
3. **Act**: `Uno` (`pi/robot/serial_link.py`) validates `P`/`PONG` handshakes with retries, buffers `\n`-terminated serial packets, and sends clamped `M,<left>,<right>,<ms>` pulses (`±175`, `1..500 ms`) to the Arduino Uno + L298N H-bridge.

---

## Assumptions

- Flat indoor floor with matte green tape (`~35 mm`) and controlled indoor lighting (`pi/cam_setup.sh` locks C270 exposure).
- `:8080` MJPEG/JSON diagnostic HUD is intended strictly for **trusted local networks** (`127.0.0.1` default; requires `HUD_TOKEN` / `--hud-token` on `--hud-host 0.0.0.0`).
- HC-SR04 `< 20 cm` stop is **demo-grade** and cannot detect low obstacles below its acoustic cone.
- Open-loop 4WD drive has no wheel encoders (no odometry); `MAX_PWM = 175` limits RMS voltage on `6 V` BO motors.
- Benchmark latency figures (`tests/benchmark.py`) were measured on Windows 11 AMD64 (`Python 3.14.3`); Raspberry Pi 4 figures await hardware measurement via `scripts/bench_pi.sh`.

---

## Security

See [**SECURITY.md**](SECURITY.md):
- **HUD (`:8080`)**: Loopback default, `GET`/`HEAD` only (`405` otherwise), zero motor-control routes, `X-Content-Type-Options: nosniff`, `Cache-Control: no-store`, strict CSP, per-IP `429` limit, and `hmac.compare_digest` `HUD_TOKEN` verification.
- **Input & Supply Chain**: Strict device/path validators (`validate_camera_source`, `validate_serial_port`, `validate_log_path`), line-buffered serial parsing with repeated-error stop, pinned `pi/requirements.txt`, `pip-audit --strict`, `bandit`, `CodeQL`, and Dependabot.

---

## Testing

- **Python (`tests/test_green_go.py`, `tests/test_web_accessibility.py`)**: `20` unit, golden-master (`tests/fixtures/golden_master.json`), Hypothesis fuzz, HUD auth/405, serial split-packet, curve-slowdown, telemetry analyzer, and HTML/CSS a11y checks (**`94%` coverage**).
- **Arduino C++ (`tests/test_arduino_firmware.cpp`)**: `cppcheck` clean + `7/7` firmware safety scenarios in CI.
- **Run Locally**:
  ```bash
  python3 -m coverage run --source=pi -m unittest discover -s tests -v
  python3 -m coverage report --fail-under=90
  ruff check pi tests tools
  ruff format --check pi tests tools
  python3 tests/benchmark.py --iterations 500
  pip-audit -r pi/requirements.txt --strict
  ```

---

## Accessibility

- Single `h1`, logical heading hierarchy, semantic `header`/`nav`/`main`/`footer` landmarks, and skip-to-content link.
- Native `<button type="button">` controls (`min-height: 44px`), `:focus-visible` outlines, `prefers-reduced-motion`, `aria-live="polite"` simulator state & `reason` readouts, and verified `>= 4.5:1` contrast in dark & light modes.

---

## Hardware Build & Documentation

- [**Hardware Engineering Reference**](docs/HARDWARE_A_TO_Z.md) | [**Algorithms**](docs/ALGORITHMS.md) | [**Architecture**](docs/ARCHITECTURE.md) | [**Comparison & Scenarios**](docs/NOVELTY_AND_COMPARISON.md)
- [**Verification & Benchmarks**](docs/BENCHMARKS.md) | [**Security Policy**](SECURITY.md) | [**Deployment Guide**](docs/DEPLOY.md) | [**Contributing**](CONTRIBUTING.md)

---

## Run Options (`pi/green_go.py` & `tools/`)

```bash
python3 -m venv .venv && source .venv/bin/activate
pip install -r pi/requirements.txt
chmod +x pi/cam_setup.sh && ./pi/cam_setup.sh
python3 pi/green_go.py --camera 0
```

| Flag / Tool | Default | Purpose |
| ----------- | ------- | ------- |
| `--hud-host` (`--host`) | `127.0.0.1` | HUD bind host (remote LAN requires `--hud-host 0.0.0.0` + `HUD_TOKEN`) |
| `--hud-port` (`--web`) | `8080` | MJPEG / JSON HUD port |
| `--hud-token` / `HUD_TOKEN` | unset | Auth token required for non-loopback HUD binding |
| `--hud-jpeg-quality` | `60` | JPEG compression quality (`10..95`) |
| `--log-level` | `INFO` | `DEBUG`, `INFO`, `WARNING`, or `ERROR` |
| `--controller` | `p` | `p` (default) or opt-in `pid` (`--kp`, `--ki`, `--kd`) |
| `--approach-slowdown` | off | Linearly scale speed between `60 cm` and `20 cm` |
| `--curve-slowdown` | off | Trim speed when far-band lookahead detects `|curvature| > 18 px` |
| `--recover-lost` | off | Briefly pivot toward last known error sign (`1.5 s`) on line loss |
| `--sonar-window` | `5` | Pi-side ultrasonic median filter window size |
| `--telemetry-log` | unset | Safe `.jsonl` file path for post-run analysis via `tools/analyze_run.py` |
| `--dry-run` | off | Run vision + HUD without opening an Arduino serial port |
| `tools/calibrate_hsv.py` | — | Suggest HSV bounds from sample tape/background photos |
| `tools/analyze_run.py` | — | Summarize `.jsonl` session tracking stability and safety stops |

---

## Known Limitations

- Single forward HC-SR04 cannot detect low floor obstacles below its beam or side collisions during pivots.
- `arduino/robot_slave/robot_slave.ino` blocks all `M` commands (including reverse) while fault-latched until `R` passes a `>= 20 cm` ping.
- Verify the L298N onboard `5 V` regulator jumper is removed (`3S 18650` full charge `12.6 V > 12 V` limit) and verify motor terminal voltage after the `~1.4–2.0 V` L298N drop.
- Physical Raspberry Pi 4 track FPS, PID hardware tuning, and runtime remain to be measured on hardware (`./scripts/bench_pi.sh`).
