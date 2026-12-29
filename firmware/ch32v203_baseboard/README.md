# MicroDuck V1 CH32V203K8T6 Baseboard Firmware

<p align="center"><b>English</b> | <a href="README_CN.md">简体中文</a></p>

Real-time firmware for `CH32V203K8T6` (RISC-V, `8 MHz HSE × 18 = 144 MHz`) driving up to 15 Unitree S288 servos (IDs `0..14`) over a `4.000 Mbps` single-wire half-duplex bus, sampling the onboard `ICM-42670-P` 6-axis IMU, and exchanging atomic batch frames with Raspberry Pi 4B over `921600 bps` UART (`0xAA 0x55` binary protocol).

Measured performance: 14 servos and the 6-axis IMU synchronize in a single atomic frame at `110.4 Hz` (`7.95 ms` average RTT, `200/200` zero packet loss).

---

## Directory Layout

```text
ch32v203_baseboard/
├── Core/                      # RISC-V core headers, startup assembly (startup_ch32v20x_D6.S) & linker script (Link.ld)
├── Peripheral/                # WCH CH32V20x Standard Peripheral Library (RCC / GPIO / SPI / USART / DMA / MISC)
├── User/
│   ├── board_config.h         # Pin mapping, 144 MHz clock constants & protocol parameters
│   ├── ch32v20x_conf.h        # Peripheral header aggregation
│   ├── ch32v20x_it.{c,h}      # USART2 IDLE & exception interrupt handlers
│   ├── system_ch32v20x.{c,h}  # 8 MHz HSE × 18 = 144 MHz startup initialization
│   └── main.c                 # Entry point & main event loop
├── BSP/
│   ├── bsp_clock.{c,h}        # 144 MHz HSE fingerprint check & self-healing (guards against WCH-LinkE HSI override)
│   ├── bsp_tim.{c,h}          # 64-bit SysTick monotonic microsecond timer
│   ├── bsp_spi_imu.{c,h}      # SPI1 (4.5 MHz) + PA4 software chip-select
│   ├── bsp_uart_servo.{c,h}   # USART1 4 Mbps single-wire half-duplex driver (early-stop RX + 0.7 V idle FE tolerance)
│   └── bsp_uart_pi.{c,h}      # USART2 921600 bps circular DMA RX (1024 B) + IDLE frame notification
├── Drivers/
│   ├── drv_icm42670p.{c,h}    # ICM-42670-P (±4 g / ±500 dps / 200 Hz) SPI register driver
│   └── drv_s288.{c,h}         # Unitree S288 20 B cmd / 26 B feedback codec & word-MSB CRC32
├── App/
│   ├── app_protocol.h         # Pi ↔ MCU 0xAA 0x55 binary batch synchronization protocol definitions
│   ├── app_control.{c,h}      # Multi-servo batch transaction, IMU sampling, 500 ms arm watchdog & SWD probe hooks
│   └── app_pi_bridge.{c,h}    # UART parser state machine (0xAA55 batch sync + text diagnostics + 20 B passthrough)
└── build.ps1                  # One-command build, SWD symbol manifest export & WCH-LinkE flashing script
```

---

## Hardware Pinout & Clock Plan

| Peripheral | Pins | Configuration | Notes |
| --- | --- | --- | --- |
| **External Crystal** | `PD0 / PD1` (`Y2 = 8 MHz`) | `SYSCLK = 144 MHz`, `PCLK2 = 144 MHz`, `PCLK1 = 72 MHz` | Runtime `bsp_clock_ensure_hse()` prevents `5 Mbps` drift after debugger attach |
| **Servo Bus** | `PA9` (`USART1` Half-Duplex), `PA10` (`U6 DIR`) | `USART1 @ 4.000 Mbps` (`BRR = 36`, 0% error) | `PA10=1` TX, `PA10=0` RX; early-stop RX + `25 B` missing-`0xFC` recovery |
| **Raspberry Pi UART** | `PA2 (TX)`, `PA3 (RX)` → `J2` | `USART2 @ 921600 bps` (`BRR = 78.125`) | `DMA1_Channel6` `1024 B` ring buffer + IDLE line interrupt |
| **Onboard IMU** | `PA4..PA7` (`CS/SCK/MISO/MOSI`) | `SPI1 @ 4.5 MHz` (`ICM-42670-P`, `WHO_AM_I = 0x67`) | `±4 g` (`8192 LSB/g`), `±500 dps` (`65.536 LSB/dps`), `200 Hz` |

---

## Build & Flash

Requires [MounRiver Studio 2](http://www.mounriver.com/) (bundled RISC-V GCC & WCH OpenOCD) and a WCH-LinkE connected to `J11` (SWD):

```powershell
# Build only (generates build/microduck_v1.elf / .bin / .mailbox / .swd)
powershell -ExecutionPolicy Bypass -File .\build.ps1

# Specify custom MounRiver Studio path, build, flash, and verify
powershell -ExecutionPolicy Bypass -File .\build.ps1 -MounRiver "C:\MounRiver\MounRiver_Studio2" -Flash
```

---

## Binary Batch Synchronization Protocol (`0xAA 0x55`)

All multi-byte integer fields are little-endian. Every frame ends with `CRC16-CCITT` (`poly = 0x1021`, `init = 0xFFFF`) computed over `cmd` through the end of `payload`.

```text
[0xAA] [0x55] [cmd:1B] [seq:1B] [flags:1B] [count:1B] [payload:NB] [crc16_le:2B]
```

| Command ID | Direction | Name | Description |
| --- | --- | --- | --- |
| **`0x01` / `0x81`** | Pi ↔ MCU | `SYNC_EXCHANGE` / `SYNC_STATE` | Sends `count × 14 B` servo commands; returns `20 B` IMU/status header + `count × 14 B` servo feedback |
| **`0x02` / `0x82`** | Pi ↔ MCU | `SET_ARM` / `ARM_ACK` | `flags = 1` arms actuators (`500 ms` watchdog auto-disarm); `flags = 0` disarms immediately |
| **`0x03` / `0x83`** | Pi ↔ MCU | `PING_INFO` | Returns firmware version, core clock, IMU `WHO_AM_I`, status flags, and packet counters |

### Safety Mechanisms

1. **Default Disarmed on Boot**: Until `SET_ARM(1)` is received, all incoming commands are downgraded to zero-torque queries (`S288_MODE_LOCK`).
2. **500 ms Hardware Watchdog**: If no valid `SYNC_EXCHANGE` arrives within `500 ms` while armed, the MCU automatically disarms.
3. **S288 Hardware Timeout Flag**: Armed frames can assert `PROTO_CMD_FLAG_TIMEOUT (0x01)` to engage each servo's internal `1 s` communication timeout.
