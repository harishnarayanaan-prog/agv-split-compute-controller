## Summary
Describe what changed and why.

## Safety & Verification Checklist
- [ ] Firmware safety invariants preserved (`-1` sensor fail-safe, latched fault lockout, `<= 500 ms` watchdog)
- [ ] `pytest tests --cov=pi/robot` passes (`>= 95%` branch + line coverage)
- [ ] `ruff check`, `mypy --strict`, `bandit`, and `vulture` pass with 0 errors
- [ ] `npm run format:check`, `npm run lint`, `npm run test:js`, and `npm run test:e2e` pass (`0` axe violations)
- [ ] `g++` Arduino C++ firmware tests (`7/7`), `clang-format`, & `cppcheck` pass
- [ ] Flagged any `.ino`/`.cpp`/`.h` change as **needs hardware verification before flashing**
