# THIRD-PARTY NOTICES & ATTRIBUTIONS

<p align="center"><a href="THIRD_PARTY_NOTICES.md">English</a> | <b>简体中文</b></p>

本项目在以下优秀开源项目与标准库基础上完成硬件重构与固件开发，分发本仓库或其衍生作品时请保留本声明。

## 1. Pollen Robotics — MicroDuck

- **上游仓库**：<https://github.com/pollen-robotics/microduck>、<https://github.com/pollen-robotics/microduck_rl>
- **协议**：代码 `Apache-2.0`；3D 模型 `CC BY-NC-SA`
- **致谢说明**：本项目沿用了原版 MicroDuck 的双足关节几何骨架基准与外观形态，并将全部机械结构件面向宇树 Unitree S288 无刷数字舵机、树莓派 4B 以及自研 CH32V203 MicroDuck V1 控制底板进行了重新设计与装配校准。

## 2. Antoine Pirrone — Open Duck Mini

- **上游仓库**：<https://github.com/apirrone/Open_Duck_Mini>
- **协议**：`Apache-2.0`
- **致谢说明**：MicroDuck 的前身与开源社区参考。

## 3. WCH（沁恒微电子）— CH32V20x Standard Peripheral Library

- **位置**：`firmware/ch32v203_baseboard/Core/` 与 `firmware/ch32v203_baseboard/Peripheral/`
- **说明**：芯片内核启动文件与标准外设驱动库版权归南京沁恒微电子股份有限公司所有，按官方 SDK 授权随固件工程分发用于编译。

## 4. Unitree（宇树科技）— S288 舵机通信协议

- **说明**：S288 `4 Mbps` `20 B` / `26 B` 通信帧结构与字序 CRC32 算法参考宇树官方技术资料实现；本仓库不重新分发宇树官方版权手册，请从宇树官方渠道获取。
