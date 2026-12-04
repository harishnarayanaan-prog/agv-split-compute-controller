# Benchmarks & Verification Methodology

This document separates **synthetic compute-budget benchmarks** from **automated verification gates**, **camera pipeline configuration targets**, and **pending physical robot track runs**.

---

## 1. Synthetic Vision & HUD Compute Budget (`tests/benchmark.py --iterations 500`)

Measured on `Windows-11-10.0.26300-SP0 AMD64` (`Python 3.14.3`) over `320x240` synthetic + sample track frames:

| Stage | Measured Compute Latency | Share of 30 FPS (`33.33 ms`) Frame Budget |
| ----- | ------------------------ | ----------------------------------------- |
| HSV Mask + Connected-Component Centroid (`VisionTracker.detect`) | `mean = 0.968 ms` (`p50 = 0.863`, `p95 = 1.562`, `p99 = 2.513 ms`) | `2.90%` |
| MJPEG HUD Composite + JPEG Encode (`render_hud_jpeg`) | `mean = 0.981 ms` (`p50 = 0.843`, `p95 = 1.563`, `p99 = 2.349 ms`) | `2.94%` |
| Combined Vision + HUD Compute | **`1.949 ms`** | **`5.85%`** (`max_centroid_err = 0.00 px`) |

---

## 2. Logitech C270 Hardware Capture Configuration Targets (Theoretical)

On the physical Raspberry Pi 4 target, OpenCV capture throughput is bounded by the Logitech C270 USB webcam (`30 FPS` max hardware frame rate, `CAP_PROP_BUFFERSIZE = 1` to drop internal frame queuing):

- **Default Track Geometry (`320x240 @ 30 FPS`)** or **VGA (`640x480 @ 30 FPS`)** (configured via `RobotConfig.width`/`height`, `--fps 30`, `--buffer-size 1`):
  - **Local OpenCV Processing (`--no-hud` or `--pixel-format yuyv`)**: Requests raw `YUYV` (`~18.4 MB/s` at `640x480`) to avoid CPU JPEG decoding overhead when HTTP streaming is off.
  - **Remote HUD Streaming (`--pixel-format mjpg`, default when HUD active)**: Requests hardware `MJPG` compression from the camera.
- **Expected End-to-End Camera Pipeline Latency**: `~50 ms to 130 ms` (USB UVC exposure/transfer + frame read on Pi 4), where the `320x240 -> 640x480` capture step dominates USB latency while OpenCV ROI compute remains `< 3 ms`.
- **Physical Track Measurements (`./scripts/bench_pi.sh`)**: Pending direct execution on physical Raspberry Pi 4 hardware (existing `sysbench cpu` plots verify quad-core ARM integer scaling only, not camera/vision FPS).

---

## 3. Automated Verification Matrix

| Gate / Suite | Scope | Observed Result |
| ------------ | ----- | --------------- |
| **Python Unit, Property-Fuzz, Golden-Master, JS Parity & A11y Tests** (`pytest tests --cov=pi/robot`) | `test_config.py`, `test_vision.py`, `test_decision.py`, `test_hud.py`, `test_serial_link.py`, `test_cli_and_loop.py`, `test_js_parity.py`, `test_web_accessibility.py` | **27 passed**, **`95.71%` branch + line coverage** (`>= 95%` gate) |
| **Python Static Analysis & Security** (`ruff`, `mypy`, `bandit`, `vulture`, `pip-audit`) | `ruff check` (`E,F,W,I,B,UP,S,SIM,N,C90,D,ANN,PL,RUF,PTH`), `mypy --strict`, `bandit`, `vulture`, `pip-audit --strict` | **0 errors, 0 CVEs, 0 dead-code findings** |
| **Arduino C++ Static & Safety Latch Tests** (`cppcheck`, `g++ -Wall -Wextra -Werror`) | `safety_controller.{h,cpp}`, `robot_slave.ino`, `motor_test.ino`, `test_arduino_firmware.cpp` | **0 warnings**, **7/7 safety scenarios passing in CI** |
| **CodeQL & Shell** | Python, JS/TS, C++, GitHub Actions; `bash -n` + `shellcheck` | **0 alerts** in CI |

---

## 4. Reproduce Locally

```bash
python3 -m pytest tests --cov=pi/robot --cov-report=term-missing -v
ruff check pi tests tools
mypy pi
bandit -r pi -c pyproject.toml
pip-audit -r pi/requirements.txt --strict
python3 tests/benchmark.py --iterations 500 --fixture tests/fixtures/sample_track.png
cppcheck --enable=warning,performance,portability --error-exitcode=1 --language=c++ -DUNIT_TEST -Itests -Iarduino/robot_slave arduino/robot_slave/safety_controller.cpp arduino/robot_slave/robot_slave.ino arduino/motor_test/motor_test.ino tests/test_arduino_firmware.cpp
```
