# Benchmarks & Verification Methodology

This document separates **synthetic compute-budget benchmarks** from **automated verification gates**, **camera pipeline configuration targets**, and **pending physical robot track runs**.

---

## 1. Synthetic Vision & HUD Compute Budget (`tests/benchmark.py --iterations 500`)

Measured standalone on `01fa751` (`Windows-11-10.0.26300-SP0 | Python 3.14.3`) over `320x240` synthetic frames and `tests/fixtures/sample_track.png` (`cpu_util = 416.9%`):

| Stage | Measured Compute Latency | Share of 30 FPS (`33.33 ms`) Frame Budget |
| ----- | ------------------------ | ----------------------------------------- |
| HSV Mask + Connected-Component Centroid (`VisionTracker.detect`) | `mean = 0.941 ms` (`p50 = 0.864`, `p95 = 1.363`, `p99 = 2.349 ms`) | `2.82%` |
| MJPEG HUD Composite + JPEG Encode (`render_hud_jpeg`) | `mean = 0.947 ms` (`p50 = 0.860`, `p95 = 1.391`, `p99 = 2.143 ms`) | `2.84%` |
| **Vision + HUD Combined** | **`1.888 ms`** (`0.941 + 0.947 ms`) | **`5.66%`** (`max_centroid_err = 0.00 px`) |

*(Pre-refactor Phase 0 baseline on `a9b4c33` (`cpu_util = 480.1%`): Vision `mean = 0.803 ms`, HUD `mean = 0.786 ms`, Vision + HUD combined `1.589 ms` = `4.77%` of `33.33 ms`; both runs confirm sub-millisecond per-stage medians `< 1 ms` and `0.00 px` centroid error.)*

---

## 2. Logitech C270 Hardware Capture Configuration Targets (Theoretical)

On the physical Raspberry Pi 4 target, OpenCV capture throughput is bounded by the Logitech C270 USB webcam (`30 FPS` hardware limit, `CAP_PROP_BUFFERSIZE = 1` to drop internal pipeline queuing):

- **Track Geometry (`320x240 @ 30 FPS` default, or `640x480 @ 30 FPS`)** configured via `--fps 30`, `--buffer-size 1`, and `--pixel-format auto`:
  - **Headless Local Processing (`--no-hud`)**: Requests raw `YUYV` (`~18.4 MB/s` at `640x480`) to avoid CPU JPEG decode overhead when HTTP streaming is off.
  - **Remote HUD Streaming (default HUD active)**: Requests hardware `MJPG` compression from the camera.
- **Expected End-to-End USB Capture Latency**: `~50 ms to 130 ms` (UVC exposure/transfer + frame read on Pi 4), where capture dominates USB latency while OpenCV ROI compute remains `< 3 ms`.

---

## 3. Automated Verification Matrix

| Gate / Suite | Scope | Observed Result |
| ------------ | ----- | --------------- |
| **Python Suite** (`pytest tests --cov=pi/robot --cov-report=term-missing`) | `test_cli_and_loop.py`, `test_config.py`, `test_decision.py`, `test_hud.py`, `test_js_parity.py`, `test_serial_link.py`, `test_vision.py`, `test_web_accessibility.py` | **27 passed**, **`95.75%` branch + line coverage** (`1270` stmts, `308` branches, `>= 95%` gate) |
| **JavaScript Unit & Parity** (`npm run test:js`) | `tests/js/app.test.mjs` (`node:test`) + `tests/test_js_parity.py` | **5 passed** (`node --test`), `0` parity mismatches |
| **Web E2E & Accessibility** (`npm run test:e2e`) | `tests/e2e/simulator.spec.mjs` (Playwright Chromium + `@axe-core/playwright`) | **2 passed** (desktop keyboard/preset + `320 px` reflow, **`0` WCAG 2.2 AA violations**) |
| **Python / JS / C++ / Shell / Docs Linters & Security** | `ruff`, `mypy --strict`, `radon cc` (`<= 10`), `bandit`, `pip-audit --require-hashes --strict`, `vulture`, `eslint`, `prettier`, `cppcheck`, `shellcheck` (CI), `tools/check_links.py`, `cyclonedx-py` | **0 errors, 0 CVEs, 0 broken relative links**, max cyclomatic complexity `B (10)` |
| **Arduino C++ Firmware Tests** | `arduino/robot_slave/safety_controller.{h,cpp}`, `robot_slave.ino`, `tests/test_arduino_firmware.cpp` | **0 compiler/cppcheck warnings**, **7/7 safety scenarios in CI** |
| **Mutation Testing** | `mutmut` on `control.py` + `decision.py` (`test_decision.py` subset via `.github/workflows/mutation.yml` run `47476353676`) | **`284 / 521` (`54.5%`) killed** (`220` survived, `17` no tests — log/reason string mutants included) |

---

## 4. Raspberry Pi 4 (pending, measured on hardware by the owner)

Run directly on the physical Raspberry Pi 4 after installing ARM hash-pinned wheels (`./scripts/gen_pi_hashes.sh`):

```bash
./scripts/bench_pi.sh
```

| Target Hardware (Arch / Python) | Vision Mean (`ms`) | HUD Mean (`ms`) | Combined Budget Share (`30 FPS`) | Hardware / Track Gain Notes |
| ------------------------------- | ------------------ | --------------- | -------------------------------- | --------------------------- |
| _Pending measurement via `./scripts/bench_pi.sh`_ | — | — | — | — |

---

## 5. Reproduce Locally

```bash
python3 -m pytest tests --cov=pi/robot --cov-report=term-missing -v
ruff check pi tests tools && mypy pi tools && bandit -r pi tools -c pyproject.toml
pip-audit -r pi/requirements.txt --require-hashes --strict --disable-pip
python3 tools/check_links.py
python3 tests/benchmark.py --iterations 500 --fixture tests/fixtures/sample_track.png
npm run format:check && npm run lint && npm run test:js && npm run test:e2e
cppcheck --enable=warning,performance,portability --error-exitcode=1 --language=c++ -DUNIT_TEST -Itests -Iarduino/robot_slave arduino/robot_slave/safety_controller.cpp arduino/robot_slave/robot_slave.ino arduino/motor_test/motor_test.ino tests/test_arduino_firmware.cpp
```
