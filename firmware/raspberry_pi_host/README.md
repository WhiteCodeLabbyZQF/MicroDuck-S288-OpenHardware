# MicroDuck V1 Raspberry Pi Host Communication & Control Package

<p align="center"><b>English</b> | <a href="README_CN.md">简体中文</a></p>

Python host package running on Raspberry Pi 4B for the MicroDuck V1 baseboard (CH32V203). Over a single UART (`/dev/ttyAMA0 @ 921600 bps`), it performs 50 Hz synchronized I/O for all 14/15 Unitree S288 servos and the onboard ICM-42670-P IMU, runs quaternion attitude estimation, enforces hardware safety interlocks, and provides bench verification utilities.

---

## Directory Layout

```text
raspberry_pi_host/
├── microduck_host/
│   ├── __init__.py            # Package exports (PEP 562 lazy import for PolicyBank/PolicyRunner to keep onnxruntime optional)
│   ├── protocol.py            # 0xAA 0x55 binary frame codec, CRC16-CCITT & S288 fixed-point unit conversion
│   ├── config.py              # Host config & calibration.json loader with schema validation
│   ├── baseboard_client.py    # /dev/ttyAMA0 sync client, frame resync & auto-disarm on exit
│   ├── imu_estimator.py       # ICM-42670-P scaling & quaternion complementary attitude filter
│   ├── axis_check.py          # Interactive forward-tilt IMU mounting axis verification
│   ├── terminal.py            # Interactive terminal ANSI heartbeat & non-blocking key reader
│   ├── motion_keys.py         # 50 Hz keyboard locomotion & stand-balance controller with safety guards
│   ├── policy_runner.py       # Optional ONNX policy interface (SHA-256 check, 53D obs, LPF/25 Hz notch)
│   └── controller.py          # Optional closed-loop RL controller (monitor / stand / walk)
├── config/
│   ├── baseboard_rl.json      # UART, IMU rotation matrix & safety threshold template for RL mode
│   └── keyboard.json          # Keyboard control & onboard U4 IMU mounting config ([-Ys, -Xs, -Zs])
├── scripts/
│   ├── verify_link.py         # Link handshake, full servo bus scan & >=50 Hz throughput benchmark
│   ├── calibrate_imu_bias.py  # 5-second stationary gyro bias calibration & gravity vector verification
│   ├── run_rl.py              # monitor / stand / walk entry point (defaults to read-only zero-torque)
│   ├── check_axes_pc.py       # PC-side SSH launcher for interactive IMU axis check
│   ├── keyboard_pc.py         # PC-side foreground keyboard sender (configurable via env vars)
│   ├── deploy_keys.py         # Atomic SFTP deployment helper
│   ├── export_motion.py       # Motion trajectory export utility
│   ├── fit_transitions.py     # Roll/get-up transition fitting helper
│   └── replay_keys.py         # Offline MuJoCo safety replay helper
├── tests/
│   ├── test_keyboard.py       # Unit tests for link lease, e-stop, arm blockers & stand balance
│   └── test_motion.py         # Unit tests for transition latch, voltage/limit/IMU guards
├── keys.sh                    # Raspberry Pi keyboard controller launcher
└── run_duck.sh                # Raspberry Pi verify / calibrate-imu / RL runner launcher
```

---

## Quick Start (Raspberry Pi 4B)

Enable the hardware UART `/dev/ttyAMA0` on Raspberry Pi (disable serial login console; add `dtoverlay=disable-bt` if needed), and install `pyserial` and `numpy` (plus `onnxruntime` if running ONNX policies):

```bash
# 1. Verify baseboard handshake, online servo IDs, and 200-frame batch throughput
./run_duck.sh verify --frames 200

# 2. Keep the robot upright and stationary to calibrate ICM-42670-P gyro bias and check gravity [0, 0, -1]
./run_duck.sh calibrate-imu --seconds 5 --save --mark-verified

# 3. Run interactive forward-tilt IMU pitch verification (writes verification flag to keyboard.json)
./keys.sh --axes

# 4. Read-only zero-torque live telemetry preview (inspect joint angles, voltage, temperature & attitude)
./keys.sh
```

### Environment Variables for PC Remote Tools (`keyboard_pc.py` / `deploy_keys.py`)

```powershell
$env:MICRODUCK_PI_HOST = "192.168.1.100"
$env:MICRODUCK_PI_USER = "pi"
# Optional: pin the Raspberry Pi Ed25519 host key (Base64); defaults to system known_hosts if unset
$env:MICRODUCK_PI_HOSTKEY_ED25519 = "<base64-ed25519-host-key>"
```

---

## Running Unit Tests (PC / No Hardware Required)

```bash
PYTHONPATH=. python -m unittest discover -s tests -v
```
