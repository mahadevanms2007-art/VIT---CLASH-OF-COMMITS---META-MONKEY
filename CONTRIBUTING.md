# Contributing

1. Fork or branch from `main`.
2. Keep safety invariants intact:
   - Ultrasonic timeouts (`pulseIn == 0`) must fail safe (`-1` -> `FAULT_SENSOR`), never return a clear distance.
   - `FAULT_OBSTACLE`, `FAULT_SENSOR`, and `FAULT_ESTOP` must remain latched until an explicit `R` reset passes a healthy ping check.
   - HTTP diagnostic routes on the Pi must remain read-only, bound to `127.0.0.1` by default, and enforce strict CSP headers without `'unsafe-inline'`.
3. Run all verification checks before opening a PR:
   ```bash
   bash -n pi/cam_setup.sh scripts/bench_pi.sh
   ruff check pi tests
   mypy pi
   bandit -r pi -c pyproject.toml
   pytest --cov=pi/robot --cov-report=term-missing --cov-fail-under=95
   node --check web/app.js && node tests/test_web_sim.mjs
   g++ -std=c++17 -Wall -Wextra -Werror tests/test_arduino_firmware.cpp -o /tmp/fw_test && /tmp/fw_test
   ```
