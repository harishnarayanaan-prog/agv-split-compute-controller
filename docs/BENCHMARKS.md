# Benchmarks & Verification Methodology

This document separates **synthetic compute-budget benchmarks** from **automated verification gates**, **camera pipeline configuration targets**, and **pending physical robot track runs**.

---

## 1. Synthetic Vision & HUD Compute Budget (`tests/benchmark.py --iterations 500`)

Measured standalone on `Windows-11-10.0.26300-SP0 | Python 3.14.3` over `320x240` synthetic frames and `tests/fixtures/sample_track.png` (`cpu_util = 330.2%`):

| Stage | Measured Compute Latency | Share of 30 FPS (`33.33 ms`) Frame Budget |
| ----- | ------------------------ | ----------------------------------------- |
| HSV Mask + Connected-Component Centroid (`VisionTracker.detect`) | `mean = 1.140 ms` (`p50 = 0.866`, `p95 = 2.897`, `p99 = 4.980 ms`) | `3.42%` |
| MJPEG HUD Composite + JPEG Encode (`render_hud_jpeg`) | `mean = 1.017 ms` (`p50 = 0.834`, `p95 = 1.870`, `p99 = 2.936 ms`) | `3.05%` |
| **Vision + HUD Combined** | **`2.157 ms`** (`1.140 + 1.017 ms`) | **`6.47%`** (`max_centroid_err = 0.00 px`) |

---

## 2. Logitech C270 Hardware Capture Configuration Targets (Theoretical)

On the physical Raspberry Pi 4 target, OpenCV capture throughput is bounded by the Logitech C270 USB webcam (`30 FPS` hardware limit, `CAP_PROP_BUFFERSIZE = 1` to drop internal pipeline queuing):

- **Track Geometry (`320x240 @ 30 FPS` default, or `640x480 @ 30 FPS`)** configured via `--fps 30`, `--buffer-size 1`, and `--pixel-format auto`:
  - **Headless Local Processing (`--no-hud`)**: Requests raw `YUYV` (`~18.4 MB/s` at `640x480`) to avoid CPU JPEG decode overhead when HTTP streaming is off.
  - **Remote HUD Streaming (default HUD active)**: Requests hardware `MJPG` compression from the camera.
- **Expected End-to-End USB Capture Latency**: `~50 ms to 130 ms` (UVC exposure/transfer + frame read on Pi 4), where capture dominates USB latency while OpenCV ROI compute remains `< 3 ms`.
- **Physical Raspberry Pi 4 Benchmarks (`./scripts/bench_pi.sh`)**: Pending execution on the physical robot hardware by the maintainer (never fabricated here; `sysbench cpu` figures elsewhere measure quad-core ARM integer scaling only).

---

## 3. Automated Verification Matrix

| Gate / Suite | Scope | Observed Result |
| ------------ | ----- | --------------- |
| **Python Suite** (`pytest tests --cov=pi/robot --cov-report=term-missing -v`) | `test_cli_and_loop.py`, `test_config.py`, `test_decision.py`, `test_hud.py`, `test_js_parity.py`, `test_serial_link.py`, `test_vision.py`, `test_web_accessibility.py` | **27 passed**, **`95.85%` branch + line coverage** (`1244 stmts`, `300 branches`, `>= 95%` gate) |
| **JavaScript Unit & Parity** (`npm run test:js`) | `tests/js/app.test.mjs` (`node:test`) + `tests/test_js_parity.py` | **5 passed** (`node --test`), `0` parity mismatches |
| **Web E2E & Accessibility** (`npm run test:e2e`) | `tests/e2e/simulator.spec.mjs` (Playwright Chromium + `@axe-core/playwright`) | **2 passed** (desktop keyboard/preset + `320 px` reflow, **`0` WCAG 2.2 AA violations**) |
| **Python / JS / C++ / Shell / Docs Linters & Security** | `ruff`, `mypy --strict`, `bandit`, `pip-audit --strict`, `vulture`, `eslint`, `prettier`, `cppcheck`, `shellcheck`, `tools/check_links.py`, `cyclonedx-py` | **0 errors, 0 CVEs, 0 broken relative links**, CycloneDX SBOM validated |
| **Arduino C++ Firmware Tests** | `arduino/robot_slave/safety_controller.{h,cpp}`, `robot_slave.ino`, `tests/test_arduino_firmware.cpp` | **0 compiler/cppcheck warnings**, **7/7 safety scenarios in CI** |
| **Mutation Testing** | `mutmut` on `pi/robot` (`[tool.mutmut]` + `.github/workflows/mutation.yml`) | On-demand CI `workflow_dispatch` gate |

---

## 4. Reproduce Locally

```bash
python3 -m pytest tests --cov=pi/robot --cov-report=term-missing -v
ruff check pi tests tools && mypy pi tools && bandit -r pi tools -c pyproject.toml
pip-audit -r pi/requirements.txt --strict
python3 tools/check_links.py
python3 tests/benchmark.py --iterations 500 --fixture tests/fixtures/sample_track.png
npm run format:check && npm run lint && npm run test:js && npm run test:e2e
cppcheck --enable=warning,performance,portability --error-exitcode=1 --language=c++ -DUNIT_TEST -Itests -Iarduino/robot_slave arduino/robot_slave/safety_controller.cpp arduino/robot_slave/robot_slave.ino arduino/motor_test/motor_test.ino tests/test_arduino_firmware.cpp
```
