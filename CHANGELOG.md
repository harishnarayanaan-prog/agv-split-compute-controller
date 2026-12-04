# Changelog

All notable changes to this project will be documented in this file.

## [1.1.0] - 2026-12-05

### Added
- Installable Python package configuration (`pyproject.toml` with `green-go` entry point).
- Enum-based FSM states/faults/actions (`RobotMode`, `FaultState`, `DriveAction`) and typed telemetry context.
- Optional TLS support (`--hud-tls-cert`, `--hud-tls-key`) and sliding-window per-IP rate limiting on the diagnostic HUD.
- Low-latency camera capture controls (`--fps`, `--pixel-format`, `--buffer-size`, `CAP_PROP_BUFFERSIZE=1`).
- Modular C++ safety controller header (`arduino/robot_slave/safety_controller.h`) shared directly by firmware and host unit tests.
- Python-to-JavaScript simulator parity tests (`tests/test_js_parity.py`) and browser `// @ts-check` JSDoc annotations.
- Pre-commit configuration, `.clang-format`, `.github/CODEOWNERS`, and SHA-pinned GitHub Actions workflows.

### Changed
- Converted showcase web images from `.jpg` to `.webp` and removed redundant root files (`Dockerfile`, `CHECKS.md`, `REPO_METADATA.md`).
- Refactored complex vision, loop, HUD, and test modules into focused units with >= 95% branch coverage.
