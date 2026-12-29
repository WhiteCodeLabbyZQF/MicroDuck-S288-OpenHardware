# Firmware & Host Communication Code Overview (MicroDuck V1)

<p align="center"><b>English</b> | <a href="README_CN.md">简体中文</a></p>

This directory contains all low-level firmware and Raspberry Pi host software for the MicroDuck V1 control baseboard, organized into three modules:

```text
firmware/
├── ch32v203_baseboard/       # [Flashed to Baseboard MCU] CH32V203K8T6 RISC-V firmware (144 MHz HSE / 4 Mbps S288 / ICM-42670-P)
├── raspberry_pi_host/        # [Deployed to RPi 4B] /dev/ttyAMA0 921600 bps batch protocol, IMU estimator, guards & unit tests
└── tools/
    └── baseboard_tool.py     # [PC Bench Tool] UART 0xAA55 benchmark + WCH-LinkE SWD telemetry & servo probe
```

## End-to-End Communication Pipeline (50 Hz Control / 110.4 Hz Measured Throughput)

```text
Raspberry Pi 4B (Python) ──[/dev/ttyAMA0 @ 921600 bps, 0xAA 0x55 binary batch frame]──▶ CH32V203 V1 Baseboard (144 MHz HSE)
                                                                                              ├── USART1 (PA9/PA10 @ 4.000 Mbps) ──▶ 15× Unitree S288 Servos
                                                                                              └── SPI1 (PA4..PA7 @ 4.5 MHz)      ──▶ Onboard ICM-42670-P IMU
```

- **MCU Firmware Build & Flashing**: See [`ch32v203_baseboard/README.md`](ch32v203_baseboard/README.md).
- **Raspberry Pi Verification, IMU Calibration & Unit Tests**: See [`raspberry_pi_host/README.md`](raspberry_pi_host/README.md).
- **4 Mbps Servo Bus & Clock Self-Healing Engineering Notes**: See [`../docs/Baseboard_V1_4Mbps_Debug_Notes.md`](../docs/Baseboard_V1_4Mbps_Debug_Notes.md).
