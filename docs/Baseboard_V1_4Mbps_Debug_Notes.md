# MicroDuck V1 Baseboard 4 Mbps Servo Bus Debugging & Full-Stack Bring-Up Notes

<p align="center"><b>English</b> | <a href="Baseboard_V1_4Mbps_Debug_Notes_CN.md">简体中文</a></p>

> **Date**: 2026-12-14  
> **Hardware**: Custom MicroDuck V1 Baseboard (`CH32V203K8T6` + `SN74LVC1T45` + `ICM-42670-P`) + Unitree S288 Servos (`4 Mbps`) + Raspberry Pi 4B  
> **Outcome**: Diagnosed and permanently resolved a complete 4 Mbps servo communication failure, then refactored the MCU firmware (144 MHz HSE) and Raspberry Pi host stack to achieve **`110.4 Hz` sustained atomic sync (`7.95 ms` mean RTT, 200/200 zero packet loss)** across 14 servos + 6-axis IMU, supporting stable **50 Hz** closed-loop RL inference (65 Hz stress-tested).

---

## 1. Starting Point: Two Layered Roadblocks

During initial bring-up of the custom MicroDuck V1 baseboard, two problems collided:

1. **Zero Servo Responses**: Sending valid 4 Mbps 20-byte S288 control/query frames produced zero 26-byte replies, even though servo power and status LEDs were normal.
2. **Oscilloscope Driver Failure on Windows 11**: Our Hantek MSO5074FG oscilloscope failed to enumerate with vendor drivers on Windows 11, leaving us blind to 250 ns bit timing.

This turned out to be a textbook combination of **electrical red herrings + debugger clock side-effects + high-speed UART timing**.

---

## 2. Step-by-Step Root Cause Analysis

### Step 1: Restoring Visibility (Taking Control of the Oscilloscope)
At 4 Mbps (single bit = **250 ns**), debugging without a scope is guesswork.
- Checking the vendor `.inf` confirmed `VID_049F&PID_505A` matched, but `dstusbamd64.sys` was signed with an expired 2016 WoSign certificate rejected by Windows 11 driver signature enforcement.
- **Fix**: Bound `049F:505A` to Microsoft's signed **WinUSB** driver via **Zadig**, then communicated directly over `pyusb`/`libusb` using the scope's internal protocol definitions to capture screenshots and waveforms.

### Step 2: Eliminating the Biggest Red Herring — Why Does `DATA` Drop to `0.7 V` When a Servo Is Connected?

| Condition | `J3.1 (DATA)` to GND | `TP3 (PA9 / U6 Pin 3)` to GND |
| --- | --- | --- |
| Servo disconnected (`J3` open) | `5.0 V` | `3.3 V` |
| Servo connected (idle) | **`0.7 V`** (initially suspected bus short / weak driver) | `0 V` / low |

- **Golden-Sample A/B Comparison**: Measuring Unitree's official working USB debug board (running cleanly at 943 Hz) showed the exact same **`0.7 V` idle level** — and crisp `0–5 V` square waves during active frames!
- **Physical Reason**: Unitree S288's half-duplex `DATA` pin has an internal pull-down, naturally pulling the idle bus to ~0.7 V.
- **Firmware Implication**: Switching USART1 from TX to RX while the bus sits at `0.7 V` easily triggers a spurious **Framing Error (`FE`)** or drops the leading `0xFC` byte. The firmware must flush RX flags on direction switch and tolerate both full `26 B (FC EE)` and leading-byte-clipped `25 B (EE)` replies (verified strictly via CRC32).

### Step 3: The Smoking Gun — `5.00 Mbps` vs `4.00 Mbps` on the Oscilloscope

Zooming to **`800 ns/div`** and measuring the minimum single-bit width side by side:

| Board | Measured 1-Bit Width | Actual Baud Rate | Error vs 4.000 Mbps |
| --- | --- | --- | --- |
| Unitree Official Debug Board | **`250 ns`** | **`4.000 Mbps`** | `0.0%` |
| Custom V1 Baseboard (No Reply) | **`200 ns`** | **`5.000 Mbps`** | **`+25.0%`** (completely out of spec!) |

Asynchronous UART requires < ±2% baud error. At 5.00 Mbps, every frame arrived corrupted and failed CRC32, so the servo silently dropped all packets.

#### Why Did WCH-LinkE Shift the Baud Rate by +25%?
**WCH-LinkE / OpenOCD did NOT modify `USART1->BRR` — it silently rewrote the upstream system clock tree (`RCC->CFGR0`)!**

1. When WCH-LinkE attaches via SDI for flashing/debugging, its init script switches `RCC->CFGR0` to a crystal-independent internal clock: **`8 MHz HSI × 15 = 120 MHz`** (confirmed by reading `RCC->CFGR0 = 0x0034040A`: `PLLSRC = 0 (HSI)`, `PLLMUL = ×15`, `PPRE2 = /1` → `PCLK2 = 120 MHz`).
2. Firmware had previously computed `USART1->BRR = 96 MHz / 4 Mbps = 24`. Once WCH-LinkE bumped `PCLK2` from `96 MHz` to `120 MHz`, the actual output baud rate jumped to:
   $$f_{\text{baud}} = \frac{120\text{ MHz}}{24} = 5.000\text{ Mbps} \implies T_{\text{bit}} = 200\text{ ns}$$

#### Permanent Fix: 144 MHz HSE Clock Fingerprint + Automatic Self-Healing
Because SDI has hardware bus write access, software cannot block the debugger from modifying `RCC->CFGR0`. Instead, [`bsp_clock.c`](../firmware/ch32v203_baseboard/BSP/bsp_clock.c) implements a zero-overhead closed-loop clock guard:

1. **Lock Target to `8 MHz HSE × 18 = 144 MHz`**:
   - `PCLK2 = 144 MHz` → `USART1 @ 4.000 Mbps` gives exact integer **`BRR = 36`** (`0.00%` error, ±10 ppm crystal accuracy).
   - `PCLK1 = 72 MHz` → `USART2 @ 921600 bps` gives exact fractional **`BRR = 78.125`** (`0.00%` error).
2. **2-Register Fingerprint Check Before Every Transaction (`<100 ns` overhead)**:
   `bsp_clock_is_hse_locked()` checks `RCC->CFGR0` (`SWS=PLL`, `PLLSRC=HSE`, `PLLMUL=×18`) and `RCC_HSERDY`.
3. **Glitch-Free 5-Step Recovery + Peripheral Re-Sync**:
   If tampered with, `bsp_clock_ensure_hse()` enables HSE, switches `SYSCLK` briefly to HSI, disables PLL, re-applies `HSE × 18`, re-locks PLL, and refreshes `SystemCoreClock`, 64-bit `SysTick` divisor, `USART1->BRR`, and `USART2->BRR`.

---

## 3. Scaling From "Working" to a 110.4 Hz Production Pipeline

1. **Early-Stop Half-Duplex RX (`~220 µs` per servo)** ([`bsp_uart_servo.c`](../firmware/ch32v203_baseboard/BSP/bsp_uart_servo.c), [`drv_s288.c`](../firmware/ch32v203_baseboard/Drivers/drv_s288.c)): Replaced fixed `2000 µs` timeouts (which capped 14 servos below 35 Hz) with early exit once `>= 25 B` are received and the bus stays idle for `25 µs`.
2. **64-Bit SysTick Microsecond Timing** ([`bsp_tim.c`](../firmware/ch32v203_baseboard/BSP/bsp_tim.c)): Replaced wrap-prone 16-bit `TIM2` with hardware 64-bit `SysTick->CNT`.
3. **Single-Frame Atomic Batch Protocol `0xAA 0x55`** ([`app_protocol.h`](../firmware/ch32v203_baseboard/App/app_protocol.h)): Consolidated 15 individual UART transactions into one binary batch request/response per tick (`~3.2 ms` 4 Mbps servo bus + `~4.6 ms` 921600 bps Pi UART ≈ **`7.95 ms` total → `110.4 Hz`**).
4. **Hardware Arm Lock & 500 ms Watchdog** ([`app_control.c`](../firmware/ch32v203_baseboard/App/app_control.c)): Power-on default disarmed; automatic disarm if host communication drops for >500 ms.

### Final Bench Verification
- **200-frame batch stress test (14 servos + IMU)**: `200/200` valid frames (`0` dropped), **`110.4 Hz`**, mean RTT **`7.95 ms`** (max `8.18 ms`).
- **50 Hz RL closed loop (monitor mode)**: `7.50 ms` UART RTT + `1.92 ms` ONNX inference = **`<9.5 ms` per 20 ms tick** (>50% headroom; 65 Hz stress-tested cleanly).

---

## 4. Reusable Hardware Debugging Checklist

| # | Principle | Lesson from This Bring-Up |
| --- | --- | --- |
| 1 | Restore measurement visibility first | WinUSB + Python unlocked the scope before touching hardware |
| 2 | Always run a golden-sample A/B test | Confirmed `0.7 V` idle bus is normal S288 behavior, avoiding false rework |
| 3 | Measure 1-bit width first on silent high-speed UART | `200 ns` vs `250 ns` immediately exposed the 5 Mbps drift |
| 4 | Inspect `RCC` clock registers when baud drifts | Caught WCH-LinkE switching `PLLSRC` to `120 MHz` internal HSI |
| 5 | Make firmware immune to debuggers & bus quirks | Added runtime HSE self-healing + RX `FE` / `0xFC` tolerance |
| 6 | Budget system timing end-to-end | Atomic batch frames + early-stop RX jumped throughput from <35 Hz to 110.4 Hz |
