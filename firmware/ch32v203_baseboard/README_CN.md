# MicroDuck V1 CH32V203K8T6 底板固件

<p align="center"><a href="README.md">English</a> | <b>简体中文</b></p>

面向 `CH32V203K8T6`（RISC-V，`8 MHz HSE × 18 = 144 MHz`）的下位机实时通信固件，负责通过 `4.000 Mbps` 单线半双工串口高速轮询全部宇树 S288 舵机（ID `0..14`），同步采集板载 `ICM-42670-P` 6 轴 IMU，并通过 `921600 bps` 自定义 `0xAA 0x55` 二进制批量协议与树莓派 4B 交互。

实测性能：14 颗舵机与 6 轴 IMU 单帧原子同步速率达到 `110.4 Hz`（均值 `7.95 ms`，`200/200` 零丢包）。

---

## 目录结构

```text
ch32v203_baseboard/
├── Core/                      # RISC-V 内核头、启动汇编 (startup_ch32v20x_D6.S) 与链接脚本 (Link.ld)
├── Peripheral/                # WCH CH32V20x 标准外设库（RCC / GPIO / SPI / USART / DMA / MISC）
├── User/
│   ├── board_config.h         # 引脚映射、144 MHz 时钟常量与协议参数
│   ├── ch32v20x_conf.h        # 外设头集中包含
│   ├── ch32v20x_it.{c,h}      # USART2 IDLE 与异常中断服务
│   ├── system_ch32v20x.{c,h}  # 8 MHz HSE × 18 = 144 MHz 系统初始化
│   └── main.c                 # 固件主入口与轮询事件循环
├── BSP/
│   ├── bsp_clock.{c,h}        # 144 MHz HSE 时钟指纹检测与自愈（防 WCH-LinkE 回退 120 MHz HSI）
│   ├── bsp_tim.{c,h}          # 64 位 SysTick 微秒级单调定时器
│   ├── bsp_spi_imu.{c,h}      # SPI1 (4.5 MHz) + PA4 软件片选
│   ├── bsp_uart_servo.{c,h}   # USART1 4 Mbps 单线半双工驱动（早停 RX + 0.7 V 空闲 FE 容错）
│   └── bsp_uart_pi.{c,h}      # USART2 921600 bps DMA 循环接收（1024 B）+ IDLE 通知
├── Drivers/
│   ├── drv_icm42670p.{c,h}    # ICM-42670-P（±4 g / ±500 dps / 200 Hz）SPI 寄存器驱动
│   └── drv_s288.{c,h}         # 宇树 S288 20 B 命令 / 26 B 反馈编解码与字序 MSB CRC32
├── App/
│   ├── app_protocol.h         # 树莓派 <-> 底板 0xAA 0x55 二进制批量同步协议定义
│   ├── app_control.{c,h}      # 多舵机批量收发、IMU 同步采样、500 ms 解锁看门狗、SWD 探针钩子
│   └── app_pi_bridge.{c,h}    # 串口协议状态机（支持 0xAA55 批量同步 + 文本诊断 + 20 B 透传）
└── build.ps1                  # 一键编译、SWD 符号导出与 WCH-LinkE 烧录脚本
```

---

## 硬件引脚与时钟规划

| 外设 | 引脚 | 参数 | 说明 |
| --- | --- | --- | --- |
| **外部晶振** | `PD0 / PD1` (`Y2 = 8 MHz`) | `SYSCLK = 144 MHz`, `PCLK2 = 144 MHz`, `PCLK1 = 72 MHz` | 含 `bsp_clock_ensure_hse()` 自动纠偏，防止 WCH-LinkE 改时钟导致 `5 Mbps` 失步 |
| **舵机总线** | `PA9` (`USART1` 单线半双工), `PA10` (`U6 DIR`) | `USART1 @ 4.000 Mbps` (`BRR = 36` 零误差) | `PA10=1` 发送、`PA10=0` 接收；支持早停退出与丢首字节 `0xFC` 还原 |
| **树莓派串口** | `PA2 (TX)`, `PA3 (RX)` → `J2` | `USART2 @ 921600 bps` (`BRR = 78.125`) | `DMA1_Channel6` `1024 B` 循环缓冲 + IDLE 帧触发 |
| **板载 IMU** | `PA4..PA7` (`CS/SCK/MISO/MOSI`) | `SPI1 @ 4.5 MHz` (`ICM-42670-P`, `WHO_AM_I = 0x67`) | `±4 g` (`8192 LSB/g`)，`±500 dps` (`65.536 LSB/dps`)，`200 Hz` |

---

## 编译与烧录

需要安装 [MounRiver Studio 2](http://www.mounriver.com/)（内置 RISC-V GCC 与 WCH OpenOCD），并使用 WCH-LinkE 连接底板 `J11`（SWD 接口）：

```powershell
# 仅编译（输出 build/microduck_v1.elf / .bin / .mailbox / .swd）
powershell -ExecutionPolicy Bypass -File .\build.ps1

# 指定自定义 MounRiver 安装路径并编译烧录校验
powershell -ExecutionPolicy Bypass -File .\build.ps1 -MounRiver "C:\MounRiver\MounRiver_Studio2" -Flash
```

---

## 二进制批量同步协议（`0xAA 0x55`）

所有多字节整数字段均为小端序；末尾 2 字节为 `CRC16-CCITT`（`poly = 0x1021`，`init = 0xFFFF`），覆盖 `cmd` 至 `payload` 末尾。

```text
[0xAA] [0x55] [cmd:1B] [seq:1B] [flags:1B] [count:1B] [payload:NB] [crc16_le:2B]
```

| 命令码 | 方向 | 名称 | 说明 |
| --- | --- | --- | --- |
| **`0x01` / `0x81`** | Pi ↔ MCU | `SYNC_EXCHANGE` / `SYNC_STATE` | 下发 `count × 14 B` 舵机指令，返回 `20 B` IMU/在线掩码头 + `count × 14 B` 舵机反馈 |
| **`0x02` / `0x82`** | Pi ↔ MCU | `SET_ARM` / `ARM_ACK` | `flags = 1` 解锁使能（`500 ms` 无通信自动上锁），`flags = 0` 立即上锁 |
| **`0x03` / `0x83`** | Pi ↔ MCU | `PING_INFO` | 查询固件版本、主频、`WHO_AM_I`、状态标志与收发计数 |

### 安全保护机制

1. **上电默认上锁**：未收到 `SET_ARM(1)` 前，所有指令均自动降级为零力矩查询（`S288_MODE_LOCK`）。
2. **500 ms 硬件看门狗**：解锁后超过 `500 ms` 未收到有效 `SYNC_EXCHANGE` 帧，底板自动强制上锁。
3. **S288 硬件超时标志**：运行中可置位 `PROTO_CMD_FLAG_TIMEOUT (0x01)` 启用舵机内置 `1 s` 断链保护。
