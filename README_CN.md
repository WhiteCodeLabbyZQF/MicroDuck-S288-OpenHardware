# MicroDuck S288 Open Hardware (V1)

<p align="center"><a href="README.md">English</a> | <b>简体中文</b></p>

> **基于宇树 S288 无刷数字舵机 + 自制 CH32V203K8T6 V1 控制底板 + 树莓派 4B 的 15 自由度开源桌面双足机器人硬件平台**  
> 本仓库为 **MicroDuck V1（第一版定型硬件）开源包**，完整提供 **V1 整机 3D 打印 STL**、**SolidWorks 2026 总装配工程**、**嘉立创 EDA V1 PCB 底板工程/原理图/Gerber/3D STEP** 以及 **CH32V203 下位机固件与树莓派高速通信上位机代码**。强化学习训练与步态算法仓库将陆续整理开源。

[![Hardware License: CC BY-NC-SA 4.0](https://img.shields.io/badge/3D%20Models-CC%20BY--NC--SA%204.0-lightgrey.svg)](LICENSE-HARDWARE_CN.md)
[![Code License: Apache 2.0](https://img.shields.io/badge/Code%20%26%20Firmware-Apache%202.0-blue.svg)](LICENSE)
[![Hardware Version](https://img.shields.io/badge/Hardware-V1-blueviolet.svg)](hardware_pcb/README_CN.md)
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

- **宇树 S288 高扭矩总线舵机重构**：在 [Pollen Robotics MicroDuck](https://github.com/pollen-robotics/microduck) 骨架几何基础上，围绕 **15 颗宇树 S288 无刷数字舵机**（每腿 5 轴 + 头部 4 轴 + 下颌 1 轴，4 Mbps 单线半双工协议）全面重构结构件、金属轴承座与外壳清角，整机 70 颗底板器件与结构件均完成 **0.000 mm³ 干涉核验**。
- **自研 MicroDuck V1 一体化控制底板（CH32V203K8T6）**：板载 **ICM-42670-P 6 轴 IMU**（SPI1 @ 4.5 MHz，200 Hz 采样）、**SN74LVC1T45** 4 Mbps 单线电平转换、**SY8205** 5 V 降压为树莓派 4B 供电以及 **XT30 + SP40P12TH** 电源高边开关。
- **实测 >110 Hz 单帧原子同步**：下位机锁定 **8 MHz 外部晶振 × 18 = 144 MHz HSE**（具备防 WCH-LinkE 时钟改写自愈机制），通过 `/dev/ttyAMA0 @ 921600 bps` 自定义 `0xAA 0x55` 二进制批量协议，**14 颗舵机 + 6 轴 IMU 实测稳定 110.4 Hz（均值 7.95 ms，200/200 零丢包）**，为 50 Hz 强化学习闭环留出超过 50% 时间裕量。
- **软硬件双层安全机制**：底板上电默认上锁（未解锁降级为零力矩查询）、内置 **500 ms 硬件失联看门狗**；上位机提供供电电压/温升/倾角/跟随误差/IMU 方向校验多重联锁。

---

## ⚠️ MicroDuck V1 底板已知问题与后续优化计划（复刻必读）

> [!WARNING]
> **当前开源的 `MicroDuck V1` 底板（`hardware_pcb/MicroDuck_V1_Baseboard.eprj2`）为首版验证硬件，已通过整机 110.4 Hz 通信与树莓派闭环联调，但存在以下已知结构与电气布局问题，计划在后续版本中统一优化：**
> 1. **舵机供电飞线**：首版打板中，舵机 12 V 大电流正电源未直接集成至板内舵机供电口，实机通过底板背面粗导线将储能电容端（高边开关 `Q1` 后级 `VBAT_CTRL`）飞线引出至舵机电源总线（见下方背面实物图）；**后续版本将直接在板内补齐大电流舵机供电走线与专用接口，彻底取消飞线**。
> 2. **电解电容体积偏大**：当前两颗直插大体积电解电容（`C1`/`C2`，Ø10×12.5 mm）占位偏大，导致 V1 躯干 3D 打印外壳不得不专门开设顶开让位槽；**后续版本将优化电容选型与摆放位置，减少对躯干结构空间的挤占**。
> 3. **电源接口布局**：**后续版本将整体重新规划 XT30 主电源输入口与舵机供电分线口的位置与走线方向**，改善大电流通流能力与机内走线整洁度。
> 4. **杜邦线接口优化**：当前底板与树莓派 4B 之间采用 2.54 mm 排针/杜邦线接口（`J2`）传输 5 V 供电与串口信号，易受线材接触阻抗与松脱影响；**后续版本将优化接口选型与布局（防呆、低阻抗）**。
>
> **直接打板前请务必先阅读 [`hardware_pcb/README.md`](hardware_pcb/README_CN.md) 中的详细说明。**

<p align="center">
  <img src="assets/images/pcb_v1_top_annotated_cn.png" alt="MicroDuck V1 底板正面接口标注" width="48%"/>
  <img src="assets/images/pcb_v1_bottom_bodge_wire.jpg" alt="MicroDuck V1 底板背面与舵机供电飞线实物" width="48%"/>
</p>

---

## 硬件系统规格总览

| 子系统 | 关键配置 | 说明 |
| --- | --- | --- |
| **执行器** | 15 × 宇树 Unitree S288 无刷数字舵机 | 4 Mbps 单线半双工 TTL，三并五串拓扑（左腿 5 / 右腿 5 / 头颈颌 5） |
| **上位主控** | Raspberry Pi 4B（配 V1 四柱保护盖） | UART `/dev/ttyAMA0 @ 921600 bps` 连接底板 |
| **下位机 MCU** | WCH CH32V203K8T6 (RISC-V, LQFP-32) | 8 MHz HSE × 18 = **144 MHz**，零误差 4.000 Mbps (`BRR=36`) |
| **板载 IMU** | TDK InvenSense ICM-42670-P (6 轴) | SPI1 @ 4.5 MHz，±4 g / ±500 dps / 200 Hz，集成于底板背面 |
| **供电系统** | 3S LiPo（参考尺寸 70×36×22 mm，XT30） | 高边 PMOS 开关 `SP40P12TH` + `SY8205` (5 V / Pi) + `XC6206` (3.3 V / MCU & IMU) |
| **机械结构** | 37 个 V1 3D 打印件 | 结构件 PLA+/PETG，脚底与软嘴 TPU；配 `16×22×4`（×11）与 `10×15×3`（×3）轴承 |

<p align="center">
  <img src="assets/images/servo_bus_wiring.jpg" alt="宇树 S288 舵机三并五串实物连接" width="76%"/>
</p>

---

## 仓库目录结构

```text
MicroDuck-S288-OpenHardware/
├── README.md                                  # 项目总览（本文件）
├── LICENSE                                    # 软件与固件代码许可（Apache-2.0）
├── LICENSE-HARDWARE.md                        # 3D 模型与 CAD 衍生许可（CC BY-NC-SA 4.0）
├── THIRD_PARTY_NOTICES.md                     # 上游项目与第三方声明
├── assets/images/                             # 整机 CAD、V1 PCB 实物、剖面核验与接线图
├── mechanical/                                # 【机械与 3D 打印】MicroDuck V1 第一版
│   ├── README.md                              # 37 件打印清单、耗材/轴承/螺丝 BOM 与装机顺序
│   ├── 3d_printing_stl/                       # 全套可直接切片的 V1 STL（按部位归类，统一 _v1.stl）
│   │   ├── 01_torso/                          # 躯干左右壳、电池背包、后压条、底板、树莓派 4B 护盖
│   │   ├── 02_left_leg/                       # 左腿 9 件（含 TPU 脚底）
│   │   ├── 03_right_leg/                      # 右腿 9 件（含 TPU 脚底）
│   │   ├── 04_head_and_neck/                  # 头颈部 13 件（含 TPU 软嘴/下颌）
│   │   └── 05_reference_non_print/            # V1 PCB 参照模型（仅切片对照，勿打印）
│   └── solidworks/                            # 完整 SolidWorks 2026 总装配体（MicroDuck_S288_V1_Full_Assembly.SLDASM）
├── hardware_pcb/                              # 【PCB 底板】MicroDuck V1 第一版设计文件
│   ├── README.md                              # 电气架构、核心 BOM（含立创编号）、V1 已知问题与优化计划
│   ├── MicroDuck_V1_Baseboard.eprj2           # 嘉立创 EDA 专业版工程
│   ├── MicroDuck_V1_Baseboard.epro2           # 同版本单文件导入包（推荐直接导入嘉立创 EDA 专业版）
│   ├── MicroDuck_V1_Baseboard_Schematic.pdf   # 完整电路原理图 PDF
│   ├── MicroDuck_V1_Baseboard_Gerber_V1.zip   # V1 打板制造 Gerber（打板前请阅读飞线说明）
│   └── MicroDuck_V1_Baseboard_3D.step         # 底板 3D STEP 模型
├── firmware/                                  # 【硬件代码】下位机固件 + 树莓派通信上位机 + 诊断工具
│   ├── README.md                              # 硬件软件栈总览与快速联调指南
│   ├── ch32v203_baseboard/                    # CH32V203K8T6 完整 C 固件工程与 build.ps1
│   ├── raspberry_pi_host/                     # 树莓派串口协议栈、IMU 解算、硬件保护与单元测试
│   └── tools/baseboard_tool.py                # PC 端 UART / WCH-LinkE SWD 台架诊断工具
└── docs/                                      # 【工程文档】
    └── Baseboard_V1_4Mbps_Debug_Notes.md      # MicroDuck V1 底板 4 Mbps 通信与时钟自愈排错复盘笔记
```

---

## 快速开始

1. **3D 打印与机械装配**：查看 [`mechanical/README.md`](mechanical/README_CN.md)，按 `01_torso` ~ `04_head_and_neck` 打印全套 37 件 V1 STL；如需二次改模，直接用 SolidWorks 2026+ 打开 `mechanical/solidworks/MicroDuck_S288_V1_Full_Assembly.SLDASM`（请勿修改 `solidworks/` 内部子零件文件名以保持装配体引用完整）。
2. **PCB 审阅与打板**：查看 [`hardware_pcb/README.md`](hardware_pcb/README_CN.md)，使用嘉立创 EDA 专业版导入 `hardware_pcb/MicroDuck_V1_Baseboard.epro2` 或打开 `.eprj2`，重点核对 **V1 已知问题与舵机供电飞线说明**。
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
5. **运行上位机单元测试（PC 端无硬件也可执行）**：
   ```bash
   cd firmware/raspberry_pi_host
   PYTHONPATH=. python -m unittest discover -s tests -v
   ```

---

## 致谢与开源协议

- **代码与固件（`firmware/`、`docs/`）**：采用 [Apache License 2.0](LICENSE) 开源。
- **3D 打印模型与 CAD（`mechanical/`）**：基于 Pollen Robotics [MicroDuck](https://github.com/pollen-robotics/microduck)（CC BY-NC-SA）进行宇树 S288 与自研 MicroDuck V1 底板深度重构，按相同方式共享原则采用 [CC BY-NC-SA 4.0](LICENSE-HARDWARE_CN.md) 开源。
- 详细上游声明与参考项目清单见 [`THIRD_PARTY_NOTICES.md`](THIRD_PARTY_NOTICES_CN.md)。
