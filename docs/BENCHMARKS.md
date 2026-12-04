# Benchmarks & Verification Methodology

This document separates **synthetic compute-budget benchmarks** from **automated firmware/protocol tests** and **pending physical robot measurements**.

> **Important Honesty Note:** Synthetic image benchmarks measure CPU processing speed on `320×240` frames. On the physical robot, real-world loop throughput is bounded by the **Logitech C270 USB webcam (`~30 FPS`, `33.3 ms/frame`)**, `115200`-baud serial round-trips, and BO gearmotor mechanical inertia—not the synthetic compute ceiling.

---

## 1. Synthetic Vision Compute Budget (`tests/benchmark.py --iterations 500`)

| Stage | Measured on `Windows-11-10.0.26300-SP0 AMD64` (`Python 3.14.3`) | Share of 30 FPS (`33.33 ms`) Camera Budget |
| ----- | --------------------------------------------------------------- | ------------------------------------------ |
| HSV Mask + Connected-Component Centroid (`VisionTracker.detect`) | `mean=0.829 ms` (`p50=0.781`, `p95=1.070`, `p99=1.231 ms`) | `2.49%` |
| MJPEG HUD Composite + JPEG Encode (`render_hud_jpeg`, shared `_HUD_BUF`) | `mean=0.769 ms` (`p50=0.719`, `p95=1.039`, `p99=1.134 ms`) | `2.31%` |
| Combined Vision + HUD Compute | **`1.598 ms`** | **`4.80%`** (leaves `> 95%` margin on 30 FPS capture) |

*Note: Values represent synthetic host compute latency on the Windows 11 host above, not Raspberry Pi 4 measurements.*

---

## 2. Automated Verification Matrix (Proven vs. Pending Hardware)

| Test Layer | Method & Scope | Current Status |
| ---------- | -------------- | -------------- |
| **1. Arduino C++ Firmware Safety Tests** (`tests/test_arduino_firmware.cpp`) | Compiled with `g++ -std=c++17 -Wall -Wextra -Werror` against mocked `millis`/`pulseIn`/`Serial` | **7/7 scenarios passing** in GitHub Actions CI (`pulseIn == 0` fail-safe `-1`, latched `FAULT_OBSTACLE`/`FAULT_SENSOR`/`FAULT_ESTOP`, explicit `R` reset, `500 ms` watchdog, `MAX_PWM_ABS = 175` cap, malformed command rejection) |
| **2. Firmware Static Analysis** (`cppcheck`) | `--enable=warning,performance,portability` on both `.ino` files | **0 warnings / 0 errors** (local & CI) |
| **3. Python Unit, Golden-Master & Fuzz Tests** (`tests/test_green_go.py`, `tests/test_web_accessibility.py`) | Vision, `640x480` resize guard, golden-master fixture, PID anti-windup + LPF, curve-preview & approach slowdown, sonar median filter, HTTP HUD (`GET`/`HEAD`/`405`/auth/`429`), split-packet serial buffering, Hypothesis fuzzing, WebVTT/a11y checks | **20+ passing**, **94% coverage** |
| **4. Physical Robot Floor-Track Validation** | Physical Pi 4 + C270 + Arduino Uno + 4WD chassis on physical green tape track | **Pending live track benchmark recording** via `./scripts/bench_pi.sh` |

---

## Reproduce Locally

```bash
cppcheck --enable=warning,performance,portability --language=c++ arduino/robot_slave/robot_slave.ino arduino/motor_test/motor_test.ino
python3 -m coverage run --source=pi -m unittest discover -s tests -v
python3 -m coverage report --fail-under=90
python3 tests/benchmark.py --iterations 500
```
