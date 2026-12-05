# Changelog

All notable changes to this project will be documented in this file.

## [Unreleased]

### Added

- `scripts/gen_pi_hashes.sh` to regenerate and verify SHA-256 hash-pinned `pi/requirements.txt` directly on Raspberry Pi ARM (`aarch64` / `armv7l` / `piwheels`) hardware, plus a dedicated `"Raspberry Pi Install"` section and documented `main` branch protection rules in `docs/DEPLOY.md`.
- `npm` ecosystem monitoring (`directory: "/"`) to `.github/dependabot.yml`, `.github/ISSUE_TEMPLATE/feature_request.md`, and local `prettier` + `eslint` checks in `.pre-commit-config.yaml`.
- Plain-language architecture and trade-off rationales in `docs/DESIGN_DECISIONS.md` covering split compute, HSV vs. RGB, ROI & dual-band error, P vs. PID, watchdog/latched faults, header-only HUD auth, hash-pinning/SBOM, `YUYV` vs. `MJPG`, extracted firmware tests, and JS/Python parity.
- Empty `"Raspberry Pi 4 (pending, measured on hardware by the owner)"` benchmark results table in `docs/BENCHMARKS.md` and Markdown table row output in `scripts/bench_pi.sh`.

### Changed

- Expired stale inactive IP rate-limit buckets deterministically inside `HudHandler._acquire_ip_slot` (`_prune_expired_ips`), added `Permissions-Policy` and `X-Permitted-Cross-Domain-Policies` headers on diagnostic HUD responses, wrapped serial handshake/disconnect/parse log fields with `sanitize_log_text`, and documented cleartext HTTP risks on non-loopback LANs without `--hud-tls-cert` / `--hud-tls-key` in `SECURITY.md`.
- Extracted private helpers in `HudRenderCache.render` (`pi/robot/hud.py`), `_ControlRunner._step_vision` / `main` (`pi/robot/main.py`), and `summarize_telemetry` (`tools/analyze_run.py`) so every Python function/method across `pi/` and `tools/` passes `radon cc <= 10`.
- Updated `.github/workflows/mutation.yml` + `pyproject.toml` so `mutmut` executes cleanly on Linux CI (`284 / 521` killed on `control.py`/`decision.py` subset).
- Updated `README.md`, `docs/BENCHMARKS.md`, `web/index.html`, and `.github/PULL_REQUEST_TEMPLATE.md` to match verified test counts (`27` Python pytest, `5` JS unit, `2` Playwright/axe E2E, `7` C++ scenarios), `95.75%` branch + line coverage, and separated standalone Vision/HUD benchmark figures.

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
