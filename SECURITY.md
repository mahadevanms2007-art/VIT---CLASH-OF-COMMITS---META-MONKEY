# Security Policy

## Threat Model & Mitigations

| Attack Surface | Risk | Mitigation Implemented |
| -------------- | ---- | ---------------------- |
| **Pi Diagnostic HTTP HUD (`:8080`)** | Unauthorized LAN access to camera feed or denial-of-service | Binds to `127.0.0.1` by default; optional `--hud-token` (`HUD_TOKEN`) checked via `hmac.compare_digest`; per-IP concurrent connection cap (`4` max, `429` above limit); max active stream cap (`8`, `503` above limit); `5.0 s` socket timeout; strict `Content-Security-Policy` (`style-src 'self'`); **zero motor-control endpoints**. |
| **Static Web Showcase (`web/`, Nginx, Vercel)** | XSS, clickjacking, MIME sniffing, or inline style injection | Zero inline `style=` attributes; strict CSP (`default-src 'self'; script-src 'self'; style-src 'self'; form-action 'none'; object-src 'none'; frame-ancestors 'none'`); security headers enforced across both HTML and static asset `location` blocks in `web/nginx.conf`; `server_tokens off`. |
| **USB Serial Protocol (`115200` baud)** | Malformed commands, out-of-range PWM, stale commands if Pi hangs | Arduino `robot_slave.ino` enforces strict `parseStrictLong`, `±175` motor safety cap, `1..500 ms` pulse watchdog, persistent overflow discard (`ERR,OVERFLOW`), and latched fault states (`FAULT_OBSTACLE`, `FAULT_SENSOR`, `FAULT_ESTOP`). |
| **Physical Safety / Sensor Tampering** | Unplugged HC-SR04 failing open | Missing echoes (`pulseIn == 0`) return `-1`; `3` consecutive `-1` readings latch `FAULT_SENSOR` and halt motors until explicit `R` reset passes a healthy ping. |
| **CLI & Config Injection** | Arbitrary device paths, spoofed local URLs, or out-of-range parameters | `validate_camera_source` parses URLs strictly with `urllib.parse.urlparse`; `validate_serial_port` enforces device naming patterns; `RobotConfig` validates all geometry, HSV, PWM, and timing invariants. |
| **Supply Chain & Secrets** | Vulnerable packages or committed tokens | Version-pinned Python deps with Python-version compatibility markers, weekly Dependabot config, `bandit` (zero skipped rules), `pip-audit`, and CodeQL scanning in CI. |

## Reporting a Vulnerability

Please open a private security advisory under the **Security** tab of `https://github.com/mahadevanms2007-art/autonomous-4wd-line-follower/security/advisories/new` with reproduction details.
