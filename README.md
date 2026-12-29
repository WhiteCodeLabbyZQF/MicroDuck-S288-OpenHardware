# MicroDuck S288 Open Hardware (V1)

<p align="center"><b>English</b> | <a href="README_CN.md">简体中文</a></p>

> **An open-source 15-DOF desktop bipedal robot hardware platform powered by Unitree S288 brushless smart servos, a custom CH32V203K8T6 V1 control baseboard, and Raspberry Pi 4B.**  
> This repository is the **MicroDuck V1 (first-revision finalized hardware) open-source release**, providing the complete **V1 3D-printable STL set**, **SolidWorks 2026 full assembly**, **EasyEDA Pro V1 PCB project / schematic / Gerber / 3D STEP**, and **CH32V203 firmware + Raspberry Pi high-speed host code**. Reinforcement learning training and locomotion policies will be open-sourced separately.

[![Hardware License: CC BY-NC-SA 4.0](https://img.shields.io/badge/3D%20Models-CC%20BY--NC--SA%204.0-lightgrey.svg)](LICENSE-HARDWARE.md)
[![Code License: Apache 2.0](https://img.shields.io/badge/Code%20%26%20Firmware-Apache%202.0-blue.svg)](LICENSE)
[![Hardware Version](https://img.shields.io/badge/Hardware-V1-blueviolet.svg)](hardware_pcb/README.md)
[![MCU](https://img.shields.io/badge/MCU-CH32V203K8T6%20144MHz-green.svg)](firmware/ch32v203_baseboard/README.md)
[![Servo Bus](https://img.shields.io/badge/Servo%20Bus-Unitree%20S288%204Mbps-orange.svg)](docs/Baseboard_V1_4Mbps_Debug_Notes.md)

<p align="center">
  <img src="assets/images/assembly_4views.png" alt="MicroDuck S288 V1 Full Assembly 4-Views" width="88%"/>
</p>

<p align="center">
  <img src="assets/images/torso_pcb_closeup.png" alt="Torso and V1 Baseboard Integration Closeup" width="48%"/>
  <img src="assets/images/assembly_iso.png" alt="MicroDuck S288 V1 Isometric View" width="48%"/>
</p>

---

## Key Features

- **Re-engineered for Unitree S288 High-Torque Servos**: Built upon the kinematic geometry of [Pollen Robotics MicroDuck](https://github.com/pollen-robotics/microduck) and redesigned end-to-end around **15 × Unitree S288 brushless smart servos** (5 DOF per leg + 4-DOF neck/head + 1-DOF jaw, 4 Mbps single-wire half-duplex bus), with metal thin-wall bearing seats, refined joint clearances, and **0.000 mm³ verified interference** across all 70 PCB components and printed shells.
- **Custom MicroDuck V1 All-in-One Control Baseboard (CH32V203K8T6)**: Integrates an onboard **ICM-42670-P 6-axis IMU** (SPI1 @ 4.5 MHz, 200 Hz sampling), **SN74LVC1T45** 4 Mbps single-wire level shifter, **SY8205** 5 V buck regulator powering the Raspberry Pi 4B, and an **XT30 + SP40P12TH** high-side power switch.
- **Measured >110 Hz Single-Frame Atomic Sync**: The MCU locks to **8 MHz external HSE × 18 = 144 MHz** (with automatic clock self-healing against WCH-LinkE HSI overrides) and communicates with Raspberry Pi over `/dev/ttyAMA0 @ 921600 bps` via a custom `0xAA 0x55` binary batch protocol. **14 servos + 6-axis IMU achieve 110.4 Hz sustained (7.95 ms average RTT, 200/200 zero packet loss)**, leaving >50% timing headroom for 50 Hz RL control loops.
- **Dual-Layer Hardware & Software Safety**: Power-on default lock (all commands downgraded to zero-torque query until explicitly armed), **500 ms hardware watchdog**, plus host-side interlocks for battery voltage, temperature, tilt angle, tracking lag, and IMU axis verification.

---

## ⚠️ MicroDuck V1 PCB Known Issues & Next-Revision Roadmap (Read Before Manufacturing)

> [!WARNING]
> **The `MicroDuck V1` baseboard (`hardware_pcb/MicroDuck_V1_Baseboard.eprj2`) is our first validated hardware revision. Full 110.4 Hz communication and closed-loop testing are verified, but the following known layout/electrical issues will be addressed in the upcoming revision:**
> 1. **Servo Power Bodge Wire**: On the V1 board, the 3-pin servo header `J3` carries only half-duplex `DATA` and `GND` (no high-current 12 V servo power). High-current 12 V servo power is routed via a heavy-gauge bodge wire on the bottom side from the bulk capacitor rail (`VBAT_CTRL`, downstream of high-side MOSFET `Q1`) to the servo power bus (see bottom photo below). **The next revision will integrate dedicated high-current servo power traces and connectors directly on-board to eliminate the bodge wire.**
> 2. **Bulky Electrolytic Capacitors**: The two through-hole electrolytic capacitors (`C1`/`C2`, Ø10 × 12.5 mm) are oversized, requiring relief cutouts on top of the V1 torso shells. **The next revision will switch to lower-profile/compact capacitors and improved placement to free up torso volume.**
> 3. **Power Connector Layout**: **The XT30 battery input and servo power distribution ports will be relocated and re-routed** for cleaner internal cabling and higher current margin.
> 4. **Raspberry Pi DuPont Header**: `J2` currently uses an unkeyed 2.54 mm pin header with DuPont wires for 5 V power and UART, which is prone to contact resistance and voltage drop. **The next revision will replace it with a keyed, low-impedance connector and improved layout.**
>
> **Please read [`hardware_pcb/README.md`](hardware_pcb/README.md) carefully before fabricating V1.**

<p align="center">
  <img src="assets/images/pcb_v1_top_annotated_en.png" alt="MicroDuck V1 Baseboard Top Annotated" width="48%"/>
  <img src="assets/images/pcb_v1_bottom_bodge_wire.jpg" alt="MicroDuck V1 Baseboard Bottom with Servo Power Bodge Wire" width="48%"/>
</p>

---

## Hardware Specifications Overview

| Subsystem | Specification | Notes |
| --- | --- | --- |
| **Actuators** | 15 × Unitree S288 brushless smart servos | 4 Mbps single-wire half-duplex TTL, 3-branch × 5-daisy-chain topology (Left Leg 5 / Right Leg 5 / Head-Neck-Jaw 5) |
| **Host Computer** | Raspberry Pi 4B (with V1 4-post cover) | Connected via UART `/dev/ttyAMA0 @ 921600 bps` |
| **Baseboard MCU** | WCH CH32V203K8T6 (RISC-V, LQFP-32) | 8 MHz HSE × 18 = **144 MHz**, zero-error 4.000 Mbps (`BRR = 36`) |
| **Onboard IMU** | TDK InvenSense ICM-42670-P (6-axis) | SPI1 @ 4.5 MHz, ±4 g / ±500 dps / 200 Hz, mounted on PCB bottom |
| **Power System** | 3S LiPo (ref. 70 × 36 × 22 mm, XT30) | High-side PMOS `SP40P12TH` + `SY8205` (5 V / Pi) + `XC6206` (3.3 V / MCU & IMU) |
| **Mechanics** | 37 × V1 3D-printed parts | Structural parts in PLA+/PETG; soles & soft mouth in 95A TPU; `16×22×4` (×11) & `10×15×3` (×3) bearings |

<p align="center">
  <img src="assets/images/servo_bus_wiring.jpg" alt="Unitree S288 3-Branch 5-Chain Servo Bus Wiring" width="76%"/>
</p>

---

## Repository Structure

```text
MicroDuck-S288-OpenHardware/
├── README.md                                  # Project overview (English)
├── README_CN.md                               # 项目总览（简体中文）
├── LICENSE                                    # Software & firmware license (Apache-2.0)
├── LICENSE-HARDWARE.md / LICENSE-HARDWARE_CN.md # 3D model derivative license (CC BY-NC-SA 4.0)
├── THIRD_PARTY_NOTICES.md / _CN.md            # Upstream & third-party attributions
├── assets/images/                             # CAD views, V1 PCB photos, clearance sections & wiring
├── mechanical/                                # [Mechanics & 3D Printing] MicroDuck V1
│   ├── README.md / README_CN.md               # 37-part print list, hardware BOM & assembly guide
│   ├── 3d_printing_stl/                       # Print-ready V1 STLs (*_v1.stl, grouped by subsystem)
│   │   ├── 01_torso/                          # Left/right shells, backpack, locker, trunk base, RPi4B cover
│   │   ├── 02_left_leg/                       # 9 left-leg parts (incl. TPU sole)
│   │   ├── 03_right_leg/                      # 9 right-leg parts (incl. TPU sole)
│   │   ├── 04_head_and_neck/                  # 13 head & neck parts (incl. TPU soft mouth/jaw)
│   │   └── 05_reference_non_print/            # V1 PCB reference mesh (slicer check only, do not print)
│   └── solidworks/                            # Complete SolidWorks 2026 assembly (MicroDuck_S288_V1_Full_Assembly.SLDASM)
├── hardware_pcb/                              # [PCB Baseboard] MicroDuck V1 design files
│   ├── README.md / README_CN.md               # Electrical architecture, BOM (LCSC P/N), V1 errata & roadmap
│   ├── MicroDuck_V1_Baseboard.eprj2           # EasyEDA Pro workspace project
│   ├── MicroDuck_V1_Baseboard.epro2           # EasyEDA Pro single-file import archive (recommended)
│   ├── MicroDuck_V1_Baseboard_Schematic.pdf   # Full schematic PDF
│   ├── MicroDuck_V1_Baseboard_Gerber_V1.zip   # 4-layer manufacturing Gerbers (read errata before fab)
│   └── MicroDuck_V1_Baseboard_3D.step         # Baseboard 3D STEP model
├── firmware/                                  # [Hardware Code] MCU firmware + RPi host + bench tool
│   ├── README.md / README_CN.md               # Firmware & host software overview
│   ├── ch32v203_baseboard/                    # CH32V203K8T6 C firmware project & build.ps1
│   ├── raspberry_pi_host/                     # RPi UART protocol stack, IMU estimator, guards & tests
│   └── tools/baseboard_tool.py                # PC UART / WCH-LinkE SWD bench diagnostic tool
└── docs/                                      # [Engineering Notes]
    ├── Baseboard_V1_4Mbps_Debug_Notes.md      # 4 Mbps servo bus & HSE clock self-healing debug notes (EN)
    └── Baseboard_V1_4Mbps_Debug_Notes_CN.md   # V1 底板 4 Mbps 通信与时钟自愈排错复盘笔记（中文）
```

---

## Quick Start

1. **3D Printing & Mechanical Assembly**: See [`mechanical/README.md`](mechanical/README.md) to print all 37 V1 STLs (`01_torso` ~ `04_head_and_neck`). To edit CAD, open `mechanical/solidworks/MicroDuck_S288_V1_Full_Assembly.SLDASM` in SolidWorks 2026+ (keep internal filenames inside `solidworks/` intact to avoid broken references).
2. **PCB Review & Fabrication**: See [`hardware_pcb/README.md`](hardware_pcb/README.md). Import `hardware_pcb/MicroDuck_V1_Baseboard.epro2` into EasyEDA Pro and review the **V1 Errata & Servo Power Bodge Wire** section before ordering boards.
3. **Build & Flash CH32V203 Firmware** (Windows + MounRiver Studio 2 + WCH-LinkE):
   ```powershell
   cd firmware/ch32v203_baseboard
   powershell -ExecutionPolicy Bypass -File .\build.ps1 -Flash
   ```
4. **Raspberry Pi Link Verification & IMU Calibration**:
   ```bash
   cd firmware/raspberry_pi_host
   ./run_duck.sh verify --frames 200
   ./run_duck.sh calibrate-imu --seconds 5 --save --mark-verified
   ```
5. **Run Host Unit Tests (No Hardware Required)**:
   ```bash
   cd firmware/raspberry_pi_host
   PYTHONPATH=. python -m unittest discover -s tests -v
   ```

---

## Credits & Licenses

- **Firmware, Host Code & Docs (`firmware/`, `docs/`)**: Licensed under [Apache License 2.0](LICENSE).
- **3D Models & CAD (`mechanical/`)**: Derived from Pollen Robotics [MicroDuck](https://github.com/pollen-robotics/microduck) (CC BY-NC-SA) and redesigned for Unitree S288 servos and the custom MicroDuck V1 baseboard; released under [CC BY-NC-SA 4.0](LICENSE-HARDWARE.md).
- See [`THIRD_PARTY_NOTICES.md`](THIRD_PARTY_NOTICES.md) for complete upstream attributions.
