# MicroDuck V2 Control Baseboard PCB

<p align="center"><b>English</b> | <a href="README_CN.md">简体中文</a></p>

This directory contains the complete hardware design and manufacturing files for **`MicroDuck V2`**, the revised 4-layer control baseboard for MicroDuck S288. Built on the validated `MicroDuck V1` architecture (`CH32V203K8T6` 144 MHz RISC-V MCU + bottom-mounted `ICM-42670-P` 6-axis IMU + `4 Mbps` single-wire half-duplex servo bus + `SY8205` 5 V / 5 A buck), V2 addresses four key physical assembly and wiring issues from V1 and passes **0-DRC** verification.

<p align="center">
  <img src="MicroDuck_V2_PCB_Top.png" alt="MicroDuck V2 Baseboard Top Layer" width="48%"/>
  <img src="MicroDuck_V2_PCB_Bottom.png" alt="MicroDuck V2 Baseboard Bottom Layer" width="48%"/>
</p>

---

## V1 → V2 Optimization Summary

| # | Optimization Area | V1 Baseline | V2 Improvement |
| --- | --- | --- | --- |
| **1** | **Servo 12 V Power Bodge Wire Fix** | `J3` Pin 2 unconnected (`NC`); required a heavy-gauge bottom-side bodge wire from `C1`/`C2` (`VBAT_CTRL`) | Wired `J3` Pin 2 directly to `VBAT_CTRL` via a `55 mil` (`1.40 mm`) top-layer trace from `Q1` Pin 2 — **bodge wire completely eliminated** |
| **2** | **Low-Height Solid Polymer Capacitors (`C1`, `C2`)** | Through-hole aluminum electrolytic `25ZLH470MEFC10X12.5` (`Ø10 × H12.5 mm`, `470 µF / 25 V`); required relief cutouts in 3D-printed shells | Switched to **HONOR `RYHV25V150UF6*5` (`C48970681`)** SMD solid polymer capacitors (`Ø6.3 × H5.8 mm`, `150 µF / 25 V`, low-ESR, domestic LCSC in-stock, non-overseas) — **height cut by 6.7 mm (−53.6%)**, fully inside board outline |
| **3** | **Servo Bus Header (`J3`) Pinout Swap** | `Pin 1 = DATA`, `Pin 2 = NC`, `Pin 3 = GND` (reversed relative to S288 harness) | Swapped Pin 1 ↔ Pin 3 in schematic (`Pin 1 = GND`, `Pin 2 = 12V`, `Pin 3 = DATA`) and rotated `J3` `180°` on PCB so routing stays clean and harness plugs in directly; silkscreen updated (`GND` / `12V` / `DATA`) |
| **4** | **Raspberry Pi Header (`J2`) Shifted Inward** | Dual `1×2P` (`2.54 mm`) header close to board edge | Kept the same `PZ254V-12-04P-A40` (`C45384660`) header and shifted `J2` **`100 mil` (`2.54 mm`) inward** toward board center with aligned `RX` / `TX` / `GND` / `5V` silkscreen |

### Low-Height Capacitor Selection Details (`C1`, `C2`)

| Parameter | V1 (`C1`, `C2`) | V2 (`C1`, `C2`) | Notes |
| --- | --- | --- | --- |
| **Part Number** | `25ZLH470MEFC10X12.5` | **`RYHV25V150UF6*5`** | Conductive solid polymer SMD capacitor |
| **Manufacturer** | Rubycon | **HONOR (荣誉)** | Domestic supply, non-overseas |
| **LCSC Part Number** | — | **`C48970681`** | Cost-effective domestic stock (~$0.15 / pc) |
| **Capacitance / Voltage** | `470 µF` / `25 V` | **`150 µF` / `25 V`** | `300 µF` total solid polymer low-ESR bank for 3S (`12.6 V` max, 2× voltage derating) |
| **Dimensions (Ø × H)** | `Ø10.0 × H12.5 mm` (THT) | **`Ø6.3 × H5.8 mm` (SMD)** | **−6.7 mm height**, eliminates 3D-printed shell interference |

---

## 1. File Inventory

| File | Format | Description |
| --- | --- | --- |
| **`MicroDuck_V2_Baseboard.eprj2`** | JLCEDA / EasyEDA Pro Project | Complete 0-DRC V2 project database (schematic + 4-layer PCB + 3D models) |
| **`MicroDuck_V2_Baseboard_Gerber.zip`** | 4-Layer Gerbers + Drill | Ready-to-manufacture V2 Gerber package (no bodge wire required) |
| **`MicroDuck_V2_Baseboard_BOM.xlsx`** | Excel BOM | Full V2 Bill of Materials with domestic LCSC part numbers |
| **`MicroDuck_V2_Baseboard_PnP.xlsx`** | Excel Pick & Place | Full SMT component placement coordinates (in `mm`) |
| **`MicroDuck_V2_Baseboard_3D.step`** | STEP AP214 | Full 3D board assembly including `XT30PW-M36` and `RYHV25V150UF6*5` bodies |
| **`MicroDuck_V2_PCB.pdf`** | Multi-Page Vector PDF | Complete PCB layer plots and embedded BOM table |
| **`MicroDuck_V2_Schematic.png`** | High-Res PNG | Full V2 circuit schematic image |
| **`MicroDuck_V2_PCB_Top.png`** | PNG | V2 PCB top-layer layout preview |
| **`MicroDuck_V2_PCB_Bottom.png`** | PNG | V2 PCB bottom-layer layout preview |

---

## 2. Interfaces & CH32V203K8T6 Pin Mapping

### External Connectors

- **`J1` (`XT30PW-M36` Right-Angle Male)**: 3S LiPo main battery input (`9.5 V – 12.6 V`; `Pin 1 = VBAT_RAW (+)`, `Pin 2 = GND (-)`).
- **`SW3` (`SK12D07L2B` Slide Switch)**: Main power switch controlling high-side PMOS `Q1`.
- **`SW2` (Tactile Pushbutton)**: MCU hardware reset.
- **`J3` (`JST-PH 2.0 mm` 3P Vertical, rotated `180°` in V2)**: Unitree S288 `4 Mbps` single-wire half-duplex bus + switched 12 V power (**`Pin 1 = GND`**, **`Pin 2 = 12V (VBAT_CTRL)`**, **`Pin 3 = DATA (SERVO_BUS_SIG)`**).
- **`J2` (`PZ254V-12-04P-A40`, 2×2P `2.54 mm` Header, shifted inward)**: Raspberry Pi 4B power & UART header (`5V`, `GND`, `TX / PA2 -> Pi RXD`, `RX / PA3 <- Pi TXD`). Never power Raspberry Pi from `J2` and USB-C simultaneously.
- **`J11` (4P `2.54 mm` Header)**: WCH-LinkE SWD programming and debugging port (`GND / SWCLK / SWDIO / NRST`).

### MCU Pin Assignment (Matches Firmware `board_config.h`)

| Function | CH32V203 Pin | Peripheral / IC | Parameters |
| --- | --- | --- | --- |
| **External Crystal** | `PD0 / PD1` | `Y2` (`8 MHz ±10 ppm`) | `PLL × 18 = 144 MHz` |
| **Servo Half-Duplex Bus** | `PA9` | `USART1` (HDSEL single-wire) → `U6` | `4.000 Mbps` (`BRR = 36`) |
| **Level-Shifter Direction** | `PA10` | `U6` (`SN74LVC1T45`) `DIR` | `1 = TX` (MCU→Servo), `0 = RX` (Servo→MCU) |
| **Raspberry Pi UART** | `PA2 (TX) / PA3 (RX)` | `USART2` (`DMA1_Ch6` circular RX) → `J2` | `921600 bps` (`BRR = 78.125`) |
| **Onboard 6-Axis IMU** | `PA4..PA7` (`CS/SCK/MISO/MOSI`) | `SPI1` → `U4` (`ICM-42670-P`) | `4.5 MHz`, mounted on bottom layer |

---

## 3. Key Components BOM (with Domestic LCSC Part Numbers)

| Designator | Part Number | LCSC P/N | Package | Role & V2 Notes |
| --- | --- | --- | --- | --- |
| **`C1, C2`** | **RYHV25V150UF6*5** | **`C48970681`** | **SMD Ø6.3×5.8** | **V2 New**: `150 µF / 25 V` low-height solid polymer bulk capacitors (HONOR) |
| **`U5`** | CH32V203K8T6 | `C5372188` | LQFP-32 | `144 MHz` RISC-V MCU supporting `4 Mbps` single-wire half-duplex UART |
| **`U4`** | ICM-42670-P | `C3288646` | LGA-14 | Low-noise 6-axis SPI IMU (`±4 g` / `±500 dps` / `200 Hz`), bottom side |
| **`U6`** | SN74LVC1T45DBVR | `C7843` | SOT-23-6 | `3.3 V ↔ 5 V` single-bit bidirectional level translator (mirror fixed in V2) |
| **`U2`** | SY8205FCC | `C111875` | SO-8E | `3S` to `5 V / 5 A` synchronous buck converter powering Raspberry Pi 4B |
| **`U3`** | XC6206P332MR-G | `C5446` | SOT-23 | `5 V` to `3.3 V` LDO for MCU & IMU |
| **`Q1`** | SP40P12TH | `C48888438` | TO-252 | `-40 V / -30 A` P-MOSFET (`12 mΩ`), main high-side power switch |
| **`L1`** | FXL0630-4R7-M | `C167220` | 0630 | `4.7 µH / 6 A` power inductor for `SY8205` |
| **`Y2`** | X32258MOB4SI | `C2682775` | 3225-4P | `8 MHz ±10 ppm` crystal for accurate `4 Mbps` baud rate |
| **`D1`** | SMBJ15A | `C188412` | SMB | `15 V` unidirectional TVS surge protector |
| **`D2`** | SS54-SMB | `C908685` | SMB | `40 V / 5 A` Schottky diode (shifted `+60 mil` away from `Q1` in V2) |
| **`D3, D8`** | USBLC6-2SC6 | `C2687116` | SOT-23-6 | ESD protection arrays for communication lines |
| **`ESD`** | TPD1E05U06DPYR | `C436349` | X1SON-2 | Ultra-low-capacitance ESD diode for `4 Mbps` servo bus |
| **`FB1`** | BLM18PG121SN1D | `C14709` | 0603 | `120 Ω @ 100 MHz` power ferrite bead |
| **`J1`** | XT30PW-M36.G.B | `C30170178` | Right-Angle 2P | `20 A` horizontal battery male connector (with 3D model in V2) |
| **`J2`** | PZ254V-12-04P-A40 | `C45384660` | 2×2P 2.54 mm | Raspberry Pi 4B 5 V power & UART header (shifted `2.54 mm` inward in V2) |
| **`J3`** | B3B-PH-K-S(LF)(SN) | `C131339` | PH-3P | `2.0 mm` keyed vertical servo bus header (Pin 1↔3 swapped & `180°` rotated) |
| **`SW3`** | SK12D07L2B | `C480338` | Side Slide | 1P2T main power switch |
| **`SW2`** | TS-1101-C-W | `C318938` | SMD | Tactile reset switch |

> For the complete passive component list and SMT placement coordinates, see `MicroDuck_V2_Baseboard_BOM.xlsx` and `MicroDuck_V2_Baseboard_PnP.xlsx`.
