# 硬件固件与上位机通信代码总览（MicroDuck V1）

<p align="center"><a href="README.md">English</a> | <b>简体中文</b></p>

本目录包含 MicroDuck V1 底板相关的全部底层与上位机硬件代码，分为三个独立子模块：

```text
firmware/
├── ch32v203_baseboard/       # 【烧录至底板 MCU】CH32V203K8T6 RISC-V 固件（144 MHz HSE / 4 Mbps S288 / ICM-42670-P）
├── raspberry_pi_host/        # 【部署至树莓派 4B】/dev/ttyAMA0 921600 bps 批量同步协议栈、IMU 解算、硬件保护与测试
└── tools/
    └── baseboard_tool.py     # 【PC 台架调试工具】UART 0xAA55 链路压测 + WCH-LinkE SWD 内存与舵机探针
```

## 端到端通信链路（50 Hz 闭环 / 实测 110.4 Hz 极限吞吐）

```text
树莓派 4B (Python) ──[/dev/ttyAMA0 @ 921600 bps, 0xAA 0x55 二进制批量帧]──▶ CH32V203 V1 底板 (144 MHz HSE)
                                                                                   ├── USART1 (PA9/PA10 @ 4.000 Mbps) ──▶ 15× 宇树 S288 舵机
                                                                                   └── SPI1 (PA4..PA7 @ 4.5 MHz)      ──▶ 板载 ICM-42670-P IMU
```

- **下位机编译与烧录**：见 [`ch32v203_baseboard/README.md`](ch32v203_baseboard/README_CN.md)。
- **树莓派联调、IMU 标定与单元测试**：见 [`raspberry_pi_host/README.md`](raspberry_pi_host/README_CN.md)。
- **4 Mbps 通信与时钟自愈排错复盘**：见 [`../docs/Baseboard_V1_4Mbps_Debug_Notes.md`](../docs/Baseboard_V1_4Mbps_Debug_Notes_CN.md)。
