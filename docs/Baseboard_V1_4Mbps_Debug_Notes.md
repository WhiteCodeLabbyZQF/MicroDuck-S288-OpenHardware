# MicroDuck V1 Baseboard 4 Mbps Servo Bus Debugging & Bring-Up Notes

<p align="center"><b>English</b> | <a href="Baseboard_V1_4Mbps_Debug_Notes_CN.md">简体中文</a></p>

> **Date**: 2026-12-14  
> **Hardware**: Custom MicroDuck V1 Baseboard (`CH32V203K8T6` + `SN74LVC1T45` + `ICM-42670-P`) + Unitree S288 Servos (`4 Mbps`) + Raspberry Pi 4B  
> **Result**: Resolved a complete `4 Mbps` servo communication failure and refactored the `144 MHz` MCU firmware and Raspberry Pi host stack to achieve `110.4 Hz` sustained atomic sync (`7.95 ms` mean RTT, `200/200` zero packet loss) across 14 servos and the 6-axis IMU, supporting stable `50 Hz` closed-loop RL control (`65 Hz` stress-tested).

---

## 1. Starting Point

During initial bring-up of the custom MicroDuck V1 baseboard, two issues overlapped:

1. **No Servo Responses**: Sending valid `4 Mbps` `20 B` S288 control/query frames yielded zero `26 B` replies, even though servo power and status LEDs were normal.
2. **Oscilloscope Driver Failure on Windows 11**: Our Hantek MSO5074FG oscilloscope failed to enumerate under vendor drivers on Windows 11, leaving us blind to `250 ns` bit timing.

---

## 2. Step-by-Step Root Cause Analysis

### Step 1: Restoring Visibility (Taking Control of the Oscilloscope)

At `4 Mbps` (`250 ns` per bit), debugging without waveforms is guesswork.

- Inspecting the vendor `.inf` confirmed `VID_049F&PID_505A` matched, but `dstusbamd64.sys` carried an expired 2016 WoSign certificate rejected by Windows 11 driver signature enforcement.
- Using Zadig to bind `049F:505A` to Microsoft's signed WinUSB driver and reading the scope's internal protocol definitions via `pyusb` / `libusb` restored instant waveform capture and remote screenshots.

> **Lesson 1**: When legacy instrument drivers fail on Windows 11, check VID/PID and certificate expiry first; WinUSB with a user-space script is usually faster and cleaner than disabling kernel signature checks.

### Step 2: Eliminating the `0.7 V` Idle Bus Red Herring

| Condition | `J3.1 (DATA)` to GND | `TP3 (PA9 / U6 Pin 3)` to GND |
| --- | --- | --- |
| **Servo disconnected (`J3` open)** | `5.0 V` | `3.3 V` |
| **Servo connected (idle)** | `0.7 V` | `0 V` / low |

- Measuring Unitree's working official USB debug board (running at `943 Hz`) showed the exact same `0.7 V` idle voltage and clean `0–5 V` square waves during active frames.
- Unitree S288's half-duplex `DATA` pin has an internal pull-down, so `0.7 V` at idle is normal electrical behavior rather than a board defect.
- Switching `USART1` from TX to RX while the line sits at `0.7 V` can trigger a spurious Framing Error (`FE`) or clip the leading `0xFC` byte, so the firmware flushes RX flags on turnaround and accepts both full `26 B` (`FC EE`) and clipped `25 B` (`EE`) replies verified by CRC32.

> **Lesson 2**: Always run a golden-sample A/B comparison against a known-working reference board before suspecting hardware failure or reworking components.

### Step 3: Finding the Real Culprit — `5.00 Mbps` vs `4.00 Mbps`

Zooming to `800 ns/div` and comparing the minimum single-bit width side by side revealed the root cause immediately:

| Board | Measured 1-Bit Width | Actual Baud Rate | Error vs `4.000 Mbps` |
| --- | --- | --- | --- |
| **Unitree Official Debug Board** | `250 ns` | `4.000 Mbps` | `0.0%` |
| **Custom V1 Baseboard (No Reply)** | `200 ns` | `5.000 Mbps` | `+25.0%` |

**Conclusion: The baseboard was transmitting at `5.00 Mbps` while the servo required `4.00 Mbps`.** Because UART requires baud error under `±2%`, every frame failed CRC32 and was silently discarded by the servo.

#### Why WCH-LinkE Shifted the Baud Rate

WCH-LinkE / OpenOCD did not alter `USART1->BRR`; it rewrote the upstream system clock register `RCC->CFGR0`.

1. When attaching via SDI, WCH-LinkE switches `RCC->CFGR0` to a crystal-independent internal clock (`8 MHz HSI × 15 = 120 MHz`). Reading back `RCC->CFGR0 = 0x0034040A` confirmed `PLLSRC = 0` (HSI), `PLLMUL = ×15`, and `PPRE2 = /1` (`PCLK2 = 120 MHz`).
2. Firmware had previously set `USART1->BRR = 96 MHz / 4 Mbps = 24`. Once `PCLK2` jumped to `120 MHz`, the real baud rate became:
   $$f_{\text{baud}} = \frac{120\text{ MHz}}{24} = 5.000\text{ Mbps} \implies T_{\text{bit}} = 200\text{ ns}$$

#### Permanent Fix: `144 MHz` HSE Clock Fingerprint & Self-Healing

Because SDI has hardware bus write privileges, [`bsp_clock.c`](../firmware/ch32v203_baseboard/BSP/bsp_clock.c) implements runtime clock verification and automatic recovery:

1. Lock the system clock target to `8 MHz HSE × 18 = 144 MHz`, yielding exact `USART1->BRR = 36` (`4.000 Mbps`, `0.00%` error) on `PCLK2 = 144 MHz` and exact `USART2->BRR = 78.125` (`921600 bps`, `0.00%` error) on `PCLK1 = 72 MHz`.
2. Before every batch sync, `PING`, or SWD probe, call `bsp_clock_is_hse_locked()` (`<100 ns` overhead, reading `RCC->CFGR0` and `RCC->CTLR`).
3. If the clock fingerprint has been altered, `bsp_clock_ensure_hse()` re-enables HSE, briefly switches `SYSCLK` to HSI, disables PLL, re-applies `HSE × 18`, re-locks PLL, and refreshes `SystemCoreClock`, 64-bit `SysTick`, `USART1->BRR`, and `USART2->BRR`.

> **Lesson 3**: On silent high-speed UART links with clean signal amplitude, measure the 1-bit pulse width first and inspect `RCC` clock registers whenever debugger attachment is involved.

---

## 3. Scaling From Bring-Up to `110.4 Hz` Production Sync

1. **Early-Stop Half-Duplex RX**: Replaced fixed `2000 µs` timeouts (which capped 14 servos below `35 Hz`) in [`bsp_uart_servo.c`](../firmware/ch32v203_baseboard/BSP/bsp_uart_servo.c) and [`drv_s288.c`](../firmware/ch32v203_baseboard/Drivers/drv_s288.c) with early exit after `>= 25 B` received and `25 µs` bus idle (`~220 µs` per servo).
2. **64-Bit SysTick Microsecond Timer**: Replaced wrap-prone 16-bit `TIM2` in [`bsp_tim.c`](../firmware/ch32v203_baseboard/BSP/bsp_tim.c) with hardware 64-bit `SysTick->CNT`.
3. **Single-Frame Atomic Batch Protocol (`0xAA 0x55`)**: Consolidated 15 individual UART transactions into one binary frame per tick in [`app_protocol.h`](../firmware/ch32v203_baseboard/App/app_protocol.h) (`~3.2 ms` servo bus + `~4.6 ms` Pi UART ≈ `7.95 ms` total).
4. **Hardware Arm Lock & Watchdog**: Default disarmed at boot with automatic disarm after `500 ms` of host silence in [`app_control.c`](../firmware/ch32v203_baseboard/App/app_control.c).

### Final Bench Results

- **200-Frame Batch Stress Test (14 Servos + IMU)**: `200/200` valid frames (`0` dropped), sustained `110.4 Hz`, mean RTT `7.95 ms` (max `8.18 ms`).
- **50 Hz RL Closed Loop (Monitor Mode)**: `7.50 ms` UART RTT + `1.92 ms` ONNX inference = `<9.5 ms` per `20 ms` tick (`>50%` headroom; `65 Hz` stress-tested with zero errors).

---

## 4. Reusable Hardware Debugging Checklist

| # | Principle | Application in This Bring-Up |
| --- | --- | --- |
| **1** | Restore measurement visibility first | WinUSB + Python unlocked the oscilloscope before touching board hardware |
| **2** | Run a golden-sample A/B comparison | Verified `0.7 V` idle level is normal S288 behavior, avoiding unnecessary rework |
| **3** | Measure 1-bit width on silent UART | `200 ns` vs `250 ns` exposed the `5.00 Mbps` baud drift immediately |
| **4** | Inspect `RCC` registers on baud drift | Caught WCH-LinkE switching `PLLSRC` to `120 MHz` internal HSI |
| **5** | Make firmware resilient to debuggers & bus quirks | Added runtime HSE self-healing plus RX `FE` and missing-`0xFC` tolerance |
| **6** | Budget system timing end-to-end | Atomic batch frames + early-stop RX lifted throughput from `<35 Hz` to `110.4 Hz` |
