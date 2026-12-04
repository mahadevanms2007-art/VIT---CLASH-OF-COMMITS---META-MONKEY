# Verification & Audit Check Log (`CHECKS.md`)

All checks below execute directly in CI and locally against the repository. Hardware/track benchmarks on the physical Raspberry Pi 4 remain marked **TO BE MEASURED ON PI 4**.

---

## 1. Python Quality, Typing & Security (`ruff`, `mypy`, `bandit`, `pip-audit`)

- **`ruff check pi tests`**: Strict rules (`E,F,W,I,B,S,C90,UP,SIM,PIE,RET,PTH,RUF,PLR09`) — `All checks passed!` (exit `0`)
- **`mypy pi` (`strict = true`)**: `Success: no issues found in 8 source files` (exit `0`)
- **`bandit -r pi -c pyproject.toml`**: Zero skipped rules (`0` High / `0` Medium / `0` Low, `0` `#nosec` lines, exit `0`)
- **`pip-audit -r pi/requirements.txt`**: Enforced in CI on Python `3.12`

---

## 2. Automated Unit, Property-Fuzz & Web Tests (`pytest`, `hypothesis`, `node`)

```text
pytest --cov=pi/robot --cov-report=term-missing --cov-fail-under=95
TOTAL: 739 statements -> >= 98% coverage (Required >= 95% reached)

node --check web/app.js && node tests/test_web_sim.mjs
-> WEB_SIM_JS_TESTS_PASS (5/5 suites)
```

---

## 3. Arduino C++ Firmware Static Analysis & Unit Tests (`cppcheck` + `g++`)

```text
cppcheck --enable=warning,performance,portability --error-exitcode=1 --language=c++ arduino/robot_slave/robot_slave.ino arduino/motor_test/motor_test.ino
-> 0 warnings, 0 errors

g++ -std=c++17 -Wall -Wextra -Werror tests/test_arduino_firmware.cpp -o /tmp/fw_test && /tmp/fw_test
-> ARDUINO_FIRMWARE_CPP_TESTS_PASS (10/10 scenarios)
```

---

## 4. Synthetic Compute Benchmark vs. Physical Pi 4 Hardware

```text
python tests/benchmark.py --iterations 200
VISION_ROI_MS: p50=0.863 | p95=1.517 | p99=1.645 | mean=0.915
HUD_JPEG_MS:   p50=0.803 | p95=1.654 | p99=2.089 | mean=0.932
BUDGET_SHARE_AT_30FPS: 5.54% of 33.33 ms frame budget
OFFSET_SWEEP: detected=True | modes_exact=True | max_centroid_err=0.00 px
```

- **Pi 4 Measured Hardware Metrics (`./scripts/bench_pi.sh`)**: **TO BE MEASURED ON PI 4** (actual USB webcam capture FPS, capture-to-serial latency, stopping distance, and battery endurance).
- **Web Validation**: Strict CSP (`style-src 'self'`, zero `'unsafe-inline'`), zero inline `style=` attributes, repeated static asset security headers in `web/nginx.conf`, all local HTML asset links and button attributes verified by `test_web_security_accessibility_and_links`.
