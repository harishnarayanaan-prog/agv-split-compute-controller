# Engineering Design Decisions

This document explains each architectural and tooling decision in plain language: what was built, why it was chosen over alternatives, what trade-off it introduces, and where its limits remain.

---

## 1. Split-Compute Architecture (Raspberry Pi 4 + Arduino Uno)

- **What it is:** High-level camera capture, HSV image processing, PID/P steering math, and the read-only HTTP HUD run in Python on a Raspberry Pi 4; low-level PWM generation, ultrasonic echo polling, the `500 ms` motion watchdog, and fault latches run in C++ on an Arduino Uno connected over `115200`-baud USB serial.
- **Why it was chosen:** Linux user-space scheduling and USB webcam stalls can pause a Python loop for hundreds of milliseconds, whereas a bare-metal microcontroller reliably stops motors within `500 ms` and checks sonar every `60 ms` without OS jitter.
- **Trade-off:** Adds a USB serial link, a framed ASCII protocol (`P`/`M`/`S`/`D`/`R`/`E`), and an extra board on the chassis compared with driving L298N GPIO pins directly from the Pi.
- **Limitation:** The Arduino can only stop or drive the rear/front bank channels together as instructed (`±175` PWM) and has no knowledge of camera loss unless the Pi stops sending `M` pulses (triggering the `500 ms` watchdog).

## 2. HSV Thresholding Instead of RGB

- **What it is:** Converts BGR camera frames to OpenCV HSV (`H: 35..95`, `S: 55..255`, `V: 45..255` default) inside `VisionTracker` (`pi/robot/vision.py`) before filtering largest connected components.
- **Why it was chosen:** Hue separates green tape from gray/beige floor tiles even as overall room brightness rises and falls, whereas fixed RGB thresholds break quickly under indoor shadows or lamps.
- **Trade-off:** Requires venue-specific saturation/value calibration via `tools/calibrate_hsv.py` and still emits `LOW CONFIDENCE` warnings when dark shadows or white glare compress saturation.
- **Limitation:** Strong green objects (foliage, green shoes, painted trim) inside the lower camera field of view can match the hue range if they form a larger connected component than the tape.

## 3. Fixed ROI (`y = 90..240`) and Dual-Band Weighted Error

- **What it is:** Processes only the lower `150` rows of a `320x240` frame in pre-allocated NumPy buffers, splitting them into a near band (`y = 170..240`, weight `0.6`) and a far lookahead band (`y = 90..170`, weight `0.4`).
- **Why it was chosen:** Cropping ignores ceiling fixtures, walls, and upper background clutter while cutting per-frame pixel work by `37.5%`; adding the far band exposes sharp bends (`curvature_px = far_cx - near_cx`) before the nose leaves the tape.
- **Trade-off:** Assumes a relatively flat floor with fixed camera mount tilt; extreme camera pitch changes shift where `y = 90..240` lands on the floor.
- **Limitation:** A sharp `90 deg` corner with zero gentle lead-in radius leaves both bands briefly empty, forcing the robot into `RECENTRE` or `RECOVER` slow pivot logic.

## 4. Proportional (`P`) Default vs. Opt-In PID Controller

- **What it is:** Runs pure proportional steering (`--controller p`) by default, with an opt-in filtered PID controller (`--controller pid`, `--kp`, `--ki`, `--kd`) bounded by anti-windup integral limits (`180.0`) and derivative low-pass filtering.
- **Why it was chosen:** Open-loop `6 V` BO geared motors driven by an L298N exhibit high static friction (`MIN_PWM = 130`) and deadband hysteresis; an untuned `I` term on uneven carpet causes oscillation, whereas `P` is immediately predictable.
- **Trade-off:** Plain `P` leaves minor steady-state offset on long sweeping curves unless PID gains are tuned on the physical track.
- **Limitation:** Because the chassis has no wheel encoders, neither `P` nor PID measures true wheel RPM or heading rate—voltage sag as the `3S 18650` battery discharges shifts effective gain slightly.

## 5. `500 ms` Watchdog and Latched Faults (`< 20 cm`, `-1` Sonar)

- **What it is:** `arduino/robot_slave/safety_controller.cpp` halts motors automatically `500 ms` after the last valid `M` pulse, latches `FAULT_OBSTACLE` on `2` consecutive HC-SR04 readings `< 20 cm`, and latches `FAULT_SENSOR` on `3` consecutive `-1` missing-echo timeouts until explicit `R` reset passes a healthy `>= 20 cm` ping.
- **Why it was chosen:** Failing closed prevents runaway motors if Python crashes, USB unplugs, or the ultrasonic jumper wire loosens mid-run.
- **Trade-off:** Brief spurious acoustic drops (`3` pings = `180 ms`) or approaching within `20 cm` lock out motion until `R` is sent rather than auto-resuming silently.
- **Limitation:** A single forward-facing HC-SR04 cannot detect thin chair legs, low floor obstacles below its cone, or obstacles beside the wheels during in-place pivots; it is demo-grade protection, not certified industrial safety.

## 6. Header-Only HUD Authentication (`Authorization: Bearer` / `X-HUD-Token`)

- **What it is:** Binds the read-only `:8080` MJPEG/JSON HUD to `127.0.0.1` by default, rejects non-loopback startup without `HUD_TOKEN`/`--hud-token`, rejects `?token=` query parameters, verifies headers with `hmac.compare_digest`, limits concurrent sockets per IP (`8`), and expires sliding-window rate buckets (`120` req / `10 s`).
- **Why it was chosen:** URL tokens leak into browser history, proxy logs, and referrer headers; keeping the server read-only (`GET`/`HEAD` only) ensures no HTTP client can drive the motors.
- **Trade-off:** Opening `/stream` directly in a browser tab with `--hud-host 0.0.0.0` requires either passing custom auth headers (or an SSH tunnel / reverse proxy) rather than pasting a query-string URL.
- **Limitation:** Without `--hud-tls-cert` and `--hud-tls-key`, traffic on a non-loopback LAN uses cleartext HTTP, allowing passive sniffing of headers and JPEG frames on shared networks.

## 7. SHA-256 Hash-Pinning and Reproducible CycloneDX SBOM

- **What it is:** `pi/requirements.txt` pins exact versions plus `--hash=sha256:...` digests for `opencv-python`, `numpy`, and `pyserial`, checked in CI with `pip-audit --require-hashes --strict`; `sbom.cdx.json` captures the CycloneDX software bill of materials via `cyclonedx-py`.
- **Why it was chosen:** Prevents silent dependency drift or upstream package tampering during installation and makes every third-party component auditable offline.
- **Trade-off:** Wheel hashes are architecture-specific—CI hashes target x86_64 wheels, so Raspberry Pi ARM (`aarch64` / `armv7l`) installs must regenerate hashes on-device via `scripts/gen_pi_hashes.sh`.
- **Limitation:** Dev tools (`pi/requirements-dev.txt`) are pinned by exact `==` version in CI rather than multi-OS hash blocks to stay cross-platform across Windows and Linux contributors.

## 8. `YUYV` (`--no-hud`) vs. `MJPG` (HUD Enabled) Camera Selection

- **What it is:** `--pixel-format auto` configures the Logitech C270 for raw `YUYV` (`CAP_PROP_FPS=30`, `CAP_PROP_BUFFERSIZE=1`) when `--no-hud` runs headless, and hardware `MJPG` when the HTTP HUD streams JPEG frames.
- **Why it was chosen:** When streaming is off, ingesting uncompressed `YUYV` avoids spending Pi CPU cycles decoding JPEG before OpenCV HSV conversion; when streaming is on, hardware `MJPG` cuts USB bandwidth and pairs directly with telemetry overlay streaming.
- **Trade-off:** At `640x480 @ 30 FPS`, raw `YUYV` uses `~18.4 MB/s` USB 2.0 bandwidth, leaving less USB bus margin if extra high-rate USB devices share the same controller.
- **Limitation:** Physical C270 UVC frame timing and end-to-end capture latency (`~50–130 ms` expected) depend on Linux kernel UVC drivers and room exposure time locked by `pi/cam_setup.sh`.

## 9. Firmware Logic Extracted (`safety_controller.{h,cpp}`) for Host Testing

- **What it is:** Separates serial command parsing (`M`/`S`/`D`/`P`/`R`/`E`), PWM clamping (`±175`), duration caps (`1..500 ms`), and fault latch state transitions into standard C++ (`arduino/robot_slave/safety_controller.{h,cpp}`), leaving `robot_slave.ino` as a thin hardware pin/ISR/Serial bridge compiled directly against `tests/test_arduino_firmware.cpp`.
- **Why it was chosen:** Running `g++ -Wall -Wextra -Werror` and `cppcheck` in CI executes the exact safety logic on every push instead of drifting against a copy-pasted C++ test duplicate.
- **Trade-off:** Requires `#ifndef UNIT_TEST` guards around `<Arduino.h>` and `#ifdef __AVR__` guards around `PCINT0_vect` pin-change interrupts (`pulseIn` fallback on non-AVR host mocks).
- **Limitation:** Host C++ tests mock hardware registers, interrupts, and serial timing; they prove state-machine correctness, not physical HC-SR04 acoustics or L298N electrical voltage drop.

## 10. JavaScript and Python Simulator Parity (`robot_constants.json`)

- **What it is:** Shared thresholds (`robot_constants.json` synced against `RobotConfig`) drive both `pi/robot/decision.py` and the browser simulator (`web/app.js`), verified across presets and random inputs by `tests/test_js_parity.py` plus native `node --test` unit checks (`tests/js/app.test.mjs`).
- **Why it was chosen:** Keeps the static showcase (`GitHub Pages` / `Cloud Run` / `Vercel`) mathematically consistent with the real Raspberry Pi control law rather than acting as an unverified animation.
- **Trade-off:** Changing any core threshold or actuation rule requires updating `RobotConfig`, `web/robot_constants.json`, and JS parity fixtures together so CI stays green.
- **Limitation:** The web simulator models idealized geometry and noiseless synthetic frames—it does not simulate wheel slip, battery sag, floor glare, or USB capture jitter.
