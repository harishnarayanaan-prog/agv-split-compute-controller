# Changelog

All notable changes to this project will be documented in this file.

## [1.1.0] - 2026-12-05

### Added

- Installable Python package configuration (`pyproject.toml` with `green-go` entry point).
- Enum-based FSM states/faults/actions (`RobotMode`, `FaultState`, `DriveAction`) and typed telemetry context (`DecisionContext`).
- Optional TLSv1.2+ support (`--hud-tls-cert`, `--hud-tls-key`), header-only authentication, and bounded sliding-window per-IP rate limiting on the diagnostic HUD.
- Low-latency camera capture controls (`--fps`, `--pixel-format`, `--buffer-size`, `CAP_PROP_BUFFERSIZE=1`).
- Modular C++ safety controller (`arduino/robot_slave/safety_controller.{h,cpp}`) shared directly by `robot_slave.ino` and host unit tests, plus non-blocking AVR `PCINT0` sonar echo timing (`#ifdef __AVR__`).
- Python-to-JavaScript simulator parity tests (`tests/test_js_parity.py`), Node.js JS unit tests (`tests/js/app.test.mjs`), and Playwright + axe WCAG 2.2 AA E2E tests (`tests/e2e/simulator.spec.mjs`, including `320 px` reflow and `@media (forced-colors: active)`).
- SHA256 hash-pinned `pi/requirements.txt`, CycloneDX SBOM (`sbom.cdx.json`), non-root Nginx (`USER 101`) + `HEALTHCHECK` in `web/Dockerfile`, Dependabot coverage (`pip`, `github-actions`, `docker`, `npm`), issue/PR templates, `.clang-format`, `.pre-commit-config.yaml`, `tools/check_links.py`, `docs/images/architecture.svg`, live CI-generated `coverage.svg` badge, and SHA-pinned GitHub Actions workflows (including on-demand `mutmut` workflow).

### Changed

- Changed camera pixel-format default to `--pixel-format auto`, requesting `YUYV` when `--no-hud` is active (minimal local CPU decoding) and `MJPG` when the HTTP HUD stream is enabled (`--fps 30`, `--buffer-size 1`).
- Hardened config/telemetry logging with control-character sanitization (`sanitize_log_text`) and symlink/null-byte validation.
- Converted showcase web images from `.jpg` to `.webp` and removed redundant root documentation/container files (`Dockerfile`, `CHECKS.md`, `REPO_METADATA.md`).
- Refactored complex vision, control loop, HUD, and test modules into modular units with `>= 95%` branch + line test coverage.

## [1.0.0] - 2026-12-04

### Added

- Initial public release of the Split-Compute 4WD Green-Line AGV Controller (`pi/green_go.py`, `arduino/robot_slave/robot_slave.ino`, `arduino/motor_test/motor_test.ino`).
- Dual-band OpenCV green-tape ROI tracking, HC-SR04 ultrasonic filtering, `115200`-baud serial protocol (`P`/`M`/`S`/`D`/`R`), and `500 ms` Arduino watchdog / `< 20 cm` fault lockout.
- Interactive client-side web simulator showcase (`web/`) and GitHub Pages / Vercel / Cloud Run deployment configuration (`docs/DEPLOY.md`).
