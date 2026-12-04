# Benchmarks & Verification Methodology

This document clearly separates **synthetic compute-budget benchmarks** from **automated firmware/protocol tests** and **pending physical robot measurements**.

> **Important Honesty Note:** Synthetic image benchmarks measure CPU processing speed on `320×240` frames. On the physical robot, real-world loop throughput is bounded by the **Logitech C270 USB webcam (`~30 FPS`, `33.3 ms/frame`)**, `115200`-baud serial round-trips, and BO gearmotor mechanical inertia—not the synthetic compute ceiling.

---

## 1. Synthetic Vision Compute Budget (`tests/benchmark.py --iterations 200`)

| Stage | Host Run (`cv2 5.1.0`, Windows) | Share of 30 FPS (`33.3 ms`) Camera Budget |
| ----- | ------------------------------- | ----------------------------------------- |
| HSV Mask + Connected-Component Centroid (`find_tape`) | `~0.92 ms` mean (`p95 = 1.52 ms`) | `< 2.8%` |
| MJPEG HUD Composite + JPEG Encode (`render`) | `~0.93 ms` mean (`p95 = 1.65 ms`) | `< 2.8%` |
| Combined Vision + HUD Compute | `~1.85 ms` mean | **`5.54%`** (leaves `> 94%` margin on 30 FPS capture) |

*Values represent synthetic host compute latency and vary slightly across runs and hardware.*

---

## 2. Automated Verification Matrix (What Is Proven vs. Pending Hardware)

| Test Layer | Method & Scope | Current Status |
| ---------- | -------------- | -------------- |
| **1. Arduino C++ Firmware Safety Tests** (`tests/test_arduino_firmware.cpp`) | Compiled with `g++ -std=c++17 -Wall -Wextra -Werror` against mocked `millis`/`pulseIn`/`Serial` | **10/10 scenarios passing** (`pulseIn == 0` fail-safe `-1` with 3-hit debounce, latched `FAULT_OBSTACLE`/`FAULT_SENSOR`/`FAULT_ESTOP`, explicit `R` reset, `500 ms` watchdog, `S` stop, negative PWM polarity, overflow guard, `MAX_PWM_ABS = 175` cap, malformed command rejection) |
| **2. Firmware Static Analysis** (`cppcheck`) | `--enable=warning,performance,portability` on both `.ino` files | **0 warnings / 0 errors** |
| **3. Python Unit, Security & Property-Fuzz Tests** (`tests/test_green_go.py`) | Vision, reflection rejection, resize path, PID anti-windup, PWM slew-rate limiting, `step_fsm`, `run_loop`, `main()` lifecycle, HTTP Bearer/401/404/429/503/CSP, serial disconnect/chunking, web CSP/accessibility invariants | **`>= 98%` statement coverage** (`--cov-fail-under=95`) |
| **4. Web Simulator Unit Tests** (`tests/test_web_sim.mjs`) | `node --check web/app.js` + `node tests/test_web_sim.mjs` | **5/5 suites passing** (`clampPwm`, `rampPwm`, `rgbToOpenCvHsv`, `bandCx`, `computeNextSimState`) |
| **5. Physical Robot Floor-Track Validation** | Physical Pi 4 + C270 + Arduino Uno + 4WD chassis on physical green tape track | **Pending live track benchmark recording** (actual camera FPS, end-to-end latency, stopping distance, battery endurance) |

---

## Reproduce Locally

```bash
cppcheck --enable=warning,performance,portability --error-exitcode=1 --language=c++ arduino/robot_slave/robot_slave.ino arduino/motor_test/motor_test.ino
g++ -std=c++17 -Wall -Wextra -Werror tests/test_arduino_firmware.cpp -o /tmp/fw_test && /tmp/fw_test
ruff check pi tests && mypy pi && bandit -r pi -c pyproject.toml
pytest --cov=pi/robot --cov-report=term-missing --cov-fail-under=95
python3 tests/benchmark.py --iterations 200
node --check web/app.js && node tests/test_web_sim.mjs
```
