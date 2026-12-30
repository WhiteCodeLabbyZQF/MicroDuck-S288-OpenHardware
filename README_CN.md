# MicroDuck S288 Open Hardware (V1 / V2)

<p align="center"><a href="README.md">English</a> | <b>简体中文</b></p>

> **基于宇树 S288 舵机、自制 CH32V203K8T6 控制底板与树莓派 4B 的 15 自由度开源桌面双足机器人硬件平台**
>
> 本仓库提供 MicroDuck S288 的完整开源硬件资料，包含 V1 与 V2 3D 打印 STL、SolidWorks 2026 总装配工程、嘉立创 EDA PCB 底板工程（`v1` 实测首版与 `v2` 优化改版）、CH32V203 下位机固件和树莓派上位机通信代码。强化学习训练与步态算法仓库将另行整理开源。

[![Hardware License: CC BY-NC-SA 4.0](https://img.shields.io/badge/3D%20Models-CC%20BY--NC--SA%204.0-lightgrey.svg)](LICENSE-HARDWARE_CN.md)
[![Code License: Apache 2.0](https://img.shields.io/badge/Code%20%26%20Firmware-Apache%202.0-blue.svg)](LICENSE)
[![Hardware Version](https://img.shields.io/badge/Hardware-V2%20%28Latest%29-blueviolet.svg)](hardware_pcb/v2/README_CN.md)
[![MCU](https://img.shields.io/badge/MCU-CH32V203K8T6%20144MHz-green.svg)](firmware/ch32v203_baseboard/README_CN.md)
[![Servo Bus](https://img.shields.io/badge/Servo%20Bus-Unitree%20S288%204Mbps-orange.svg)](docs/Baseboard_V1_4Mbps_Debug_Notes_CN.md)

<p align="center">
  <img src="assets/images/assembly_4views.png" alt="MicroDuck S288 V1 整机四视图" width="88%"/>
</p>

<p align="center">
  <img src="assets/images/torso_pcb_closeup.png" alt="躯干与 V1 底板集成特写" width="48%"/>
  <img src="assets/images/assembly_iso.png" alt="MicroDuck S288 V1 整机轴测图" width="48%"/>
</p>

---

## 核心特性

- **执行器与机构**：基于 [Pollen Robotics MicroDuck](https://github.com/pollen-robotics/microduck) 的骨架几何，围绕 15 颗宇树 S288 无刷数字舵机（`4 Mbps` 单线半双工总线）重构结构件、薄壁金属轴承座与外壳清角，整机 70 颗底板器件与结构件干涉核验为 `0.000 mm³`。
- **控制底板**：采用 `CH32V203K8T6` 主控，板载 `ICM-42670-P` 6 轴 IMU（`SPI1 @ 4.5 MHz`，`200 Hz`）、`SN74LVC1T45` 单线电平转换、`SY8205` 5 V 降压供电和 `XT30` + `SP40P12TH` 高边电源开关。
- **通信性能**：下位机锁定 `8 MHz HSE × 18 = 144 MHz`（具备防调试器改写时钟的自愈机制），经 `/dev/ttyAMA0 @ 921600 bps` 运行 `0xAA 0x55` 二进制批量同步协议。14 颗舵机与 6 轴 IMU 实测同步频率为 `110.4 Hz`，平均 RTT `7.95 ms`，测试结果为 `200/200` 零丢包，为 `50 Hz` 强化学习闭环留出超过 50% 的时间裕量。
- **安全机制**：底板上电默认锁定并将指令降级为零力矩查询，内置 `500 ms` 硬件失联看门狗；上位机提供供电电压、温升、倾角、跟随误差与 IMU 方向校验等多重联锁。

---

## V2 硬件改版发布与 V1 说明

> [!TIP]
> **新复刻推荐直接选用 [`hardware_pcb/v2/`](hardware_pcb/v2/README_CN.md) 搭配 V2 闭合顶壳打印件（`P15_torso_left_shell_v2.stl` / `P26_torso_right_shell_v2.stl`）。** V2 已通过 0-DRC 校验与 `0.000 mm³` 全三维零干涉核验：
> 1. **消除舵机 12 V 供电飞线**：顶层 `55 mil` 大电流粗线直连 `VBAT_CTRL` 至 `J3` Pin 2，彻底取消背面飞线。
> 2. **低高度固态电容选型（`C1`、`C2`）**：换用 `HONOR RYHV25V150UF6*5`（`C48970681`，`Ø6.3 × H5.8 mm`），高度直降 `6.7 mm`，配套的 V2 躯干外壳顶部已**完全闭合取消半圆洞**。
> 3. **舵机接口 `J3` 线序翻转**：对调 Pin 1/Pin 3（`GND / 12V / DATA`）并旋转 `180°`，直插舵机线束不反接。
> 4. **树莓派接口 `J2` 内移**：向板中心内移 `2.54 mm`，改善装机边距。

<p align="center">
  <img src="assets/images/v2_shell_cap_clearance.png" alt="MicroDuck V2 闭合顶壳与 V2 固态电容零干涉对比" width="88%"/>
</p>

> [!WARNING]
> 如需复刻归档的 V1 首版底板（`hardware_pcb/v1/MicroDuck_V1_Baseboard.eprj2`），请先阅读 [`hardware_pcb/v1/README_CN.md`](hardware_pcb/v1/README_CN.md)（需背面飞线舵机 12 V 供电并打印带让位槽的 V1 躯干壳）。

<p align="center">
  <img src="assets/images/pcb_v1_top_annotated_cn.png" alt="MicroDuck V1 底板正面接口标注" width="48%"/>
  <img src="assets/images/pcb_v1_bottom_bodge_wire.jpg" alt="MicroDuck V1 底板背面与舵机供电飞线实物" width="48%"/>
</p>

---

## 硬件系统规格总览

| 子系统 | 关键配置 | 说明 |
| --- | --- | --- |
| **执行器** | 15 × 宇树 Unitree S288 无刷数字舵机 | `4 Mbps` 单线半双工 TTL，三并五串拓扑（左腿 5 / 右腿 5 / 头颈颌 5） |
| **上位主控** | Raspberry Pi 4B（配 V1 四柱保护盖） | UART `/dev/ttyAMA0 @ 921600 bps` 连接底板 |
| **下位机 MCU** | WCH CH32V203K8T6 (RISC-V, LQFP-32) | `8 MHz HSE × 18 = 144 MHz`，零误差 `4.000 Mbps` (`BRR = 36`) |
| **板载 IMU** | TDK InvenSense ICM-42670-P (6 轴) | `SPI1 @ 4.5 MHz`，`±4 g` / `±500 dps` / `200 Hz`，集成于底板背面 |
| **供电系统** | 3S LiPo（参考尺寸 `70 × 36 × 22 mm`，`XT30`） | `SP40P12TH` 高边开关 + `SY8205` (5 V / Pi) + `XC6206` (3.3 V / MCU & IMU) |
| **机械结构** | 37 个 V1 3D 打印件 | 结构件 PLA+/PETG，脚底与软嘴 95A TPU；配 `16×22×4`（×11）与 `10×15×3`（×3）轴承 |

<p align="center">
  <img src="assets/images/servo_bus_wiring.jpg" alt="宇树 S288 舵机三并五串实物连接" width="76%"/>
</p>

---

## 仓库目录结构

```text
MicroDuck-S288-OpenHardware/
├── README.md                                  # 项目总览（English）
├── README_CN.md                               # 项目总览（本文件）
├── LICENSE                                    # 软件与固件代码许可（Apache-2.0）
├── LICENSE-HARDWARE.md / LICENSE-HARDWARE_CN.md # 3D 模型与 CAD 衍生许可（CC BY-NC-SA 4.0）
├── THIRD_PARTY_NOTICES.md / _CN.md            # 上游项目与第三方声明
├── assets/images/                             # 整机 CAD、V1 PCB 实物、剖面核验与接线图
├── mechanical/                                # 【机械与 3D 打印】MicroDuck V1 与 V2 闭合顶壳
│   ├── README.md / README_CN.md               # 打印清单（37 件通用/V1 + 2 件 V2 闭合壳）、BOM 与装机顺序
│   ├── 3d_printing_stl/                       # 全套可直接切片的 STL（按部位归类）
│   │   ├── 01_torso/                          # V1/V2 躯干左右壳、电池背包、后压条、底板、树莓派护盖
│   │   ├── 02_left_leg/                       # 左腿 9 件（含 TPU 脚底）
│   │   ├── 03_right_leg/                      # 右腿 9 件（含 TPU 脚底）
│   │   ├── 04_head_and_neck/                  # 头颈部 13 件（含 TPU 软嘴/下颌）
│   │   └── 05_reference_non_print/            # V1 PCB 参照模型（仅切片对照，勿打印）
│   └── solidworks/                            # 完整 SolidWorks 2026 总装配体（MicroDuck_S288_V1_Full_Assembly.SLDASM）
├── hardware_pcb/                              # 【PCB 底板】分版本目录（仅保留 v1 与 v2）
│   ├── v1/                                    # 归档 V1 首版底板（eprj2/epro2/Gerber/STEP/原理图 + 双语说明）
│   └── v2/                                    # 【推荐】V2 0-DRC 改版底板（eprj2/Gerber/BOM/PnP/STEP/PDF + 双语说明）
├── firmware/                                  # 【硬件代码】下位机固件 + 树莓派通信上位机 + 诊断工具
│   ├── README.md / README_CN.md               # 硬件软件栈总览与快速联调指南
│   ├── ch32v203_baseboard/                    # CH32V203K8T6 完整 C 固件工程与 build.ps1
│   ├── raspberry_pi_host/                     # 树莓派串口协议栈、IMU 解算、硬件保护与单元测试
│   └── tools/baseboard_tool.py                # PC 端 UART / WCH-LinkE SWD 台架诊断工具
└── docs/                                      # 【工程文档】
    ├── Baseboard_V1_4Mbps_Debug_Notes.md      # 4 Mbps 通信与时钟自愈排错笔记（English）
    └── Baseboard_V1_4Mbps_Debug_Notes_CN.md   # V1 底板 4 Mbps 通信与时钟自愈排错复盘笔记（中文）
```

---

## 快速开始

1. **3D 打印与机械装配**：查看 [`mechanical/README_CN.md`](mechanical/README_CN.md)。搭配 V2 底板时请打印 **`P15_torso_left_shell_v2.stl`** 与 **`P26_torso_right_shell_v2.stl`**（闭合顶壳，无半圆洞）以及其余 35 个通用零件。
2. **PCB 审阅与打板**：查看 [`hardware_pcb/v2/README_CN.md`](hardware_pcb/v2/README_CN.md)（推荐 V2 无飞线版）或 [`hardware_pcb/v1/README_CN.md`](hardware_pcb/v1/README_CN.md)（归档 V1 版）。
3. **编译烧录 CH32V203 固件**（Windows + MounRiver Studio 2 + WCH-LinkE）：
   ```powershell
   cd firmware/ch32v203_baseboard
   powershell -ExecutionPolicy Bypass -File .\build.ps1 -Flash
   ```
4. **树莓派链路验证与 IMU 校准**：
   ```bash
   cd firmware/raspberry_pi_host
   ./run_duck.sh verify --frames 200
   ./run_duck.sh calibrate-imu --seconds 5 --save --mark-verified
   ```
5. **运行上位机单元测试（PC 端无硬件即可执行）**：
   ```bash
   cd firmware/raspberry_pi_host
   PYTHONPATH=. python -m unittest discover -s tests -v
   ```

---

## 致谢与开源协议

- **代码与固件**：`firmware/` 与 `docs/` 采用 [Apache License 2.0](LICENSE) 开源。
- **3D 打印模型与 CAD**：`mechanical/` 基于 Pollen Robotics [MicroDuck](https://github.com/pollen-robotics/microduck)（`CC BY-NC-SA`）进行宇树 S288 与自研 MicroDuck V1 底板重构，按相同方式共享原则采用 [CC BY-NC-SA 4.0](LICENSE-HARDWARE_CN.md) 开源。
- **第三方声明**：详细上游项目与库致谢见 [`THIRD_PARTY_NOTICES_CN.md`](THIRD_PARTY_NOTICES_CN.md)。
