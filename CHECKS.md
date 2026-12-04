# Verification & Audit Check Log (`CHECKS.md`)

All checks below were executed against `https://github.com/harishnarayanaan-prog/agv-split-compute-controller`. Physical Raspberry Pi 4 track measurements remain marked **TO BE MEASURED ON PI 4**.

---

## 1. Python Quality, Typing & Security (`ruff`, `mypy`, `bandit`, `pip-audit`, `CodeQL`)

- **`ruff check pi tests tools`**: `All checks passed!` (exit `0`)
- **`ruff format --check pi tests tools`**: `All files already formatted` (exit `0`)
- **`mypy pi` (`strict = true`, CI Python 3.12)**: `Success: no issues found` (exit `0`)
- **`bandit -r pi -c pyproject.toml`**: `0` findings in GitHub Actions CI
- **`pip-audit -r pi/requirements.txt --strict`**: `No known vulnerabilities found`
- **GitHub CodeQL (`python`, `javascript-typescript`)**: `0` alerts

---

## 2. Automated Python & C++ Test Suites

- **Python (`unittest` + `coverage` + `hypothesis`)**: `20+` tests passing, **`>= 94%`** coverage across `pi/`.
- **Arduino C++ Firmware (`cppcheck` + `g++`)**: `0` static analysis errors; `7/7` safety-latch scenarios passing in CI (`tests/test_arduino_firmware.cpp`).

---

## 3. Synthetic Compute Benchmark (`Windows-11-10.0.26300-SP0 AMD64`, `Python 3.14.3`)

- `tests/benchmark.py --iterations 500`: `VISION_ROI_MS mean ≈ 0.83–0.86 ms`, `HUD_JPEG_MS mean ≈ 0.77–0.85 ms`, **`~4.8–5.1%`** of `33.33 ms` 30 FPS camera frame budget, `max_centroid_err = 0.00 px`.
- **Pi 4 Hardware Metrics (`./scripts/bench_pi.sh`)**: **TO BE MEASURED ON PI 4**.
