# THIRD-PARTY NOTICES & ATTRIBUTIONS

<p align="center"><b>English</b> | <a href="THIRD_PARTY_NOTICES_CN.md">简体中文</a></p>

This project builds upon the following open-source projects and standard libraries. Please retain this notice when redistributing this repository or derivative works.

## 1. Pollen Robotics — MicroDuck

- **Repositories**: <https://github.com/pollen-robotics/microduck>, <https://github.com/pollen-robotics/microduck_rl>
- **Licenses**: Code under `Apache-2.0`; 3D models under `CC BY-NC-SA`
- **Attribution**: This project builds upon the bipedal kinematic layout and outer silhouette of MicroDuck, re-engineering all mechanical parts around Unitree S288 brushless smart servos, Raspberry Pi 4B, and the custom CH32V203 MicroDuck V1 control baseboard.

## 2. Antoine Pirrone — Open Duck Mini

- **Repository**: <https://github.com/apirrone/Open_Duck_Mini>
- **License**: `Apache-2.0`
- **Attribution**: Predecessor open-source bipedal robot and community reference.

## 3. WCH (Nanjing Qinheng Microelectronics) — CH32V20x Standard Peripheral Library

- **Location**: `firmware/ch32v203_baseboard/Core/` and `firmware/ch32v203_baseboard/Peripheral/`
- **Notice**: Core startup files and standard peripheral drivers are copyrighted by WCH and redistributed under the official WCH SDK terms for firmware compilation.

## 4. Unitree Robotics — S288 Servo Communication Protocol

- **Notice**: The `4 Mbps` `20 B` / `26 B` S288 frame format and word-MSB CRC32 implementation are based on Unitree's S288 documentation. Official Unitree manuals are copyrighted and are not redistributed in this repository.
