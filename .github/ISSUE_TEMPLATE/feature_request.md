---
name: Feature request
about: Suggest an improvement to vision tracking, safety controller, docs, or web simulator
---

## Summary
A concise description of the proposed enhancement and why it fits the split-compute AGV scope.

## Safety & Determinism Impact
- [ ] Does not weaken Arduino `< 20 cm` obstacle lockout, `-1` sensor fail-safe, or `<= 500 ms` watchdog
- [ ] Preserves `--no-hud` / CLI flags / `115200`-baud serial protocol compatibility
- [ ] Keeps Pi control-loop latency within the `30 FPS` (`33.33 ms`) frame budget

## Acceptance Criteria
1. ...
