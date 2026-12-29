# MicroDuck V1 Control Baseboard PCB & Optimization Roadmap

<p align="center"><b>English</b> | <a href="README_CN.md">简体中文</a></p>

This directory contains the complete open-source hardware design files for the custom **`MicroDuck V1`** control baseboard (first hardware revision). Mounted directly onto the upper M2 standoffs of the torso backpack, it integrates a CH32V203K8T6 MCU, onboard ICM-42670-P 6-axis IMU, 4 Mbps single-wire half-duplex servo level shifter, and dual-rail power management.

<p align="center">
  <img src="../assets/images/pcb_v1_top_annotated_en.png" alt="MicroDuck V1 Baseboard Top Annotated" width="48%"/>
  <img src="../assets/images/pcb_v1_bottom_bodge_wire.jpg" alt="MicroDuck V1 Baseboard Bottom with Servo Power Bodge Wire" width="48%"/>
</p>

---

## ⚠️ V1 Known Issues & Next-Revision (V2) Optimization Roadmap (Read First)

> [!CAUTION]
> **`MicroDuck V1` is our first validated physical board. It passes full 110.4 Hz servo + IMU synchronization and Raspberry Pi closed-loop testing, but has four known hardware issues that will be redesigned in the next revision:**
>
> 1. **Servo 12 V Power Bodge Wire (To Be Fixed)**
>    - On V1, the onboard 3-pin servo header `J3` carries only half-duplex `DATA` and `GND` (center pin unconnected — **it does NOT supply high-current servo power**).
>    - On the fabricated V1 board, high-current 12 V power for the 3-branch × 5-servo S288 bus is routed via a thick external bodge wire soldered on the bottom side from the `C1 / C2` positive rail (`VBAT_CTRL`, downstream of high-side MOSFET `Q1`), as shown in the bottom photo above.
>    - **Planned Fix**: Add dedicated high-current on-board servo power traces and power distribution connectors to completely eliminate the bodge wire.
> 2. **Power Connector Layout Optimization**
>    - The rear XT30 input sits tightly against the backpack wall, rear locker, and battery bay cabling.
>    - **Planned Fix**: Relocate and optimize both the XT30 battery input and servo power outputs for cleaner cable routing and higher current headroom.
> 3. **Oversized Electrolytic Capacitors Requiring Shell Cutouts**
>    - The two through-hole aluminum electrolytic capacitors (`C1` / `C2`, Ø10 × 12.5 mm, 470 µF / 25 V) are tall enough that the V1 left/right torso shells require top open cutouts for clearance.
>    - **Planned Fix**: Transition to more compact / lower-profile capacitors and re-optimize component placement so the 3D-printed shells remain clean and enclosed.
> 4. **Raspberry Pi DuPont Pin Header (`J2`) Optimization**
>    - V1 connects to the Raspberry Pi 4B via an unkeyed 2.54 mm header (`J2`) with DuPont jumper wires carrying both 5 V power and UART signals, which increases contact resistance and voltage drop under load.
>    - **V1 Interim Guidance**: Use short, heavy-gauge silicone wires for `J2 (5V/GND)` and **never power the Raspberry Pi from `J2` and USB-C simultaneously**.
>    - **Planned Fix**: Replace `J2` with a keyed, low-impedance connector and improve power/signal routing layout.

---

## 1. File Inventory

| File | Format | Description |
| --- | --- | --- |
| `MicroDuck_V1_Baseboard.eprj2` | EasyEDA Pro Project | Complete V1 project database |
| `MicroDuck_V1_Baseboard.epro2` | EasyEDA Pro Archive | Portable single-file import package identical to `.eprj2` (recommended for viewing/editing) |
| `MicroDuck_V1_Baseboard_Schematic.pdf` | PDF Schematic | Full circuit schematic readable without EDA software |
| `MicroDuck_V1_Baseboard_Gerber_V1.zip` | 4-Layer Gerbers + Drill | Fabricated V1 Gerber package (**note: requires the servo power bodge wire described above**) |
| `MicroDuck_V1_Baseboard_3D.step` | STEP AP214 | 3D board model including all 70 component bodies |

---

## 2. Interfaces & CH32V203K8T6 Pin Mapping

### 1. External Connectors
- **`J1` (XT30PW Horizontal Male)**: 3S LiPo main battery input (`9.5 V – 12.6 V`; flat side = `+`, chamfered side = `-`).
- **`SW3` (SK12D07L2B Slide Switch)**: Main power switch controlling high-side PMOS `Q1`.
- **`SW2` (Tactile Pushbutton)**: MCU hardware reset.
- **`J3` (JST-PH 2.0 mm 3P Vertical)**: Unitree S288 4 Mbps single-wire half-duplex bus (`Pin 1 = DATA`, `Pin 2 = NC`, `Pin 3 = GND`).
- **`J2` (2×2P 2.54 mm Header)**: Raspberry Pi 4B power & UART header:
  - Pin 1: `5V` (powers Raspberry Pi 4B)
  - Pin 2: `GND`
  - Pin 3: Baseboard `TX` (`PA2` → Pi GPIO15 / RXD)
  - Pin 4: Baseboard `RX` (`PA3` ← Pi GPIO14 / TXD)
- **`J11` (4P 2.54 mm Header)**: WCH-LinkE SWD programming & debugging port (`3V3 / SWDIO / SWCLK / GND`).

### 2. MCU Pin Assignment (Matches Firmware `board_config.h`)

| Function | CH32V203 Pin | Peripheral / IC | Parameters |
| --- | --- | --- | --- |
| External Crystal | `PD0 / PD1` | `Y2` (8 MHz ±10 ppm) | PLL × 18 = **144 MHz** |
| Servo Half-Duplex Bus | `PA9` | `USART1` (HDSEL single-wire) → `U6` | **4.000 Mbps** (`BRR = 36`) |
| Level-Shifter Direction | `PA10` | `U6 (SN74LVC1T45)` `DIR` | `1 = TX` (MCU→Servo), `0 = RX` (Servo→MCU) |
| Raspberry Pi UART | `PA2 (TX) / PA3 (RX)` | `USART2` (DMA1_Ch6 circular RX) → `J2` | **921600 bps** (`BRR = 78.125`) |
| Onboard 6-Axis IMU | `PA4 (CS) / PA5 (SCK) / PA6 (MISO) / PA7 (MOSI)` | `SPI1` → `U4 (ICM-42670-P)` | 4.5 MHz, mounted on bottom layer |

---

## 3. Key Components BOM (with LCSC Part Numbers)

| Designator | Part Number | LCSC P/N | Package | Role & Selection Notes |
| --- | --- | --- | --- | --- |
| `U5` | **CH32V203K8T6** | `C5372188` | LQFP-32 | 144 MHz RISC-V MCU supporting 4 Mbps single-wire half-duplex UART |
| `U4` | **ICM-42670-P** | `C3288646` | LGA-14 | Low-noise 6-axis SPI IMU (±4 g / ±500 dps / 200 Hz), bottom side |
| `U6` | **SN74LVC1T45DBVR** | `C7843` | SOT-23-6 | 3.3 V ↔ 5 V single-bit high-speed bidirectional level translator |
| `U2` | **SY8205FCC** | `C111875` | SO-8E | 3S-to-5 V / 5 A synchronous buck converter powering Raspberry Pi 4B |
| `U3` | **XC6206P332MR-G** | `C5446` | SOT-23 | 5 V-to-3.3 V LDO for MCU & IMU |
| `Q1` | **SP40P12TH** | `C48888438` | TO-252 | -40 V / -30 A P-MOSFET (12 mΩ), main high-side power switch |
| `L1` | **FXL0630-4R7-M** | `C167220` | 0630 | 4.7 µH / 6 A power inductor for `SY8205` |
| `C1, C2` | **25ZLH470MEFC10X12.5** | — | Ø10×12.5 | 470 µF / 25 V low-ESR bulk electrolytic capacitors (to be downsized in V2) |
| `Y2` | **X32258MOB4SI** | `C2682775` | 3225-4P | 8 MHz ±10 ppm crystal (ensures accurate 4 Mbps baud rate) |
| `D1` | **SMBJ15A** | `C188412` | SMB | 15 V unidirectional TVS surge protector |
| `D2` | **SS54** | `C22452` | SMA | 40 V / 5 A Schottky diode |
| `D3, D8` | **USBLC6-2SC6** | `C2687116` | SOT-23-6 | ESD protection arrays for communication lines |
| `ESD` | **TPD1E05U06DPYR** | `C436349` | X1SON-2 | Ultra-low-capacitance ESD diode for 4 Mbps servo bus |
| `FB1` | **BLM18PG121SN1D** | `C14709` | 0603 | 120 Ω @ 100 MHz power ferrite bead |
| `J1` | **XT30PW-M36.G.B** | `C30170178` | Right-Angle | 20 A main battery male connector |
| `J3` | **B3B-PH-K-S** | `C131339` | PH-3P | 2.0 mm keyed vertical servo bus header |
| `SW3` | **SK12D07L2B** | `C480338` | Side Slide | 1P2T main power switch |
| `SW2` | **TS-1101-C-W** | `C318938` | SMD | Tactile reset switch |

> For the full passive BOM and pick-and-place coordinates, open `MicroDuck_V1_Baseboard.epro2` in EasyEDA Pro and export directly.
