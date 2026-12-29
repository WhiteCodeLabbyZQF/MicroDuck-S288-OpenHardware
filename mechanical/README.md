# Mechanics, 3D-Printable Parts & SolidWorks Assembly (MicroDuck V1)

<p align="center"><b>English</b> | <a href="README_CN.md">简体中文</a></p>

This directory contains the complete **MicroDuck S288 V1 (first revision)** print-ready 3D-printing STL set (37 printable parts + 1 non-print PCB reference mesh) and the full **SolidWorks 2026** assembly project (76 cascading instances, 0 feature errors).

<p align="center">
  <img src="../assets/images/assembly_iso.png" alt="MicroDuck S288 V1 Isometric View" width="46%"/>
  <img src="../assets/images/v1_clearance_sections.png" alt="V1 Capacitor, Switch, and XT30 Clearance Sections" width="50%"/>
</p>

---

## 1. V1 Mechanical Design & Baseboard Integration Highlights

Designed around **15 × Unitree S288 servos** and the **MicroDuck V1 control baseboard**, all 70 PCB components and structural shells have been verified to **`0.000 mm³` interference**:

1. **Top Relief Slots for Bulk Capacitors (`C1` / `C2`)**: Because the two through-hole electrolytic capacitors on the V1 PCB (Ø10 × 12.5 mm) are tall, both left and right torso shells (`P15` / `P26`) include `R = 6.30 mm` top open relief cutouts to guarantee zero interference during vertical and lateral assembly. *(Future PCB revisions will shrink these capacitors so the torso shells can be closed up cleanly.)*
2. **Left Power Switch Window (`SW3`)**: A rounded `9.0 × 5.5 mm (R1.5)` slot on `P15_torso_left_shell_v1` gives direct fingertip access to the `SK12D07L2B` slide switch.
3. **Rear XT30 Power Pass-Through**: `P25_battery_backpack_v1` features a `12.4 × 7.5 mm` rear port, paired with an arched rear locker (`P03_rear_pcb_locker_v1`) and matching shell notches for straight XT30 mating and clean cable routing into the battery bay.
4. **Enlarged M2 Hex-Driver Access on Left Shell**: The upper-rear shell fastener tunnel on `P15` is widened (`Ø6.00 mm` outer shaft, `Ø5.20 mm` cap seat) so a standard M2 hex driver reaches the screw head without obstruction.
5. **Refined Leg Bearing Seats & RPi 4B 4-Post Cover**: All leg joints feature clearance relief for the S288 housings and thin-wall bearings, complemented by the 4-post Raspberry Pi 4B protective cover (`P38`).

> **Neck Pitch Limit Note**: Within `neck_pitch ∈ [-90°, +30°]`, the neck linkage maintains `0.000 mm³` clearance from `C1`/`C2`. In deployment software, keep `neck_pitch ≤ +45°`.

---

## 2. Complete 3D-Printing Part List (37 Printable Parts, Units: mm, Flattened `Z_min = 0`)

Recommended print settings: `0.20 mm` layer height, `3–4` perimeters, `20%–30%` Gyroid infill. Use **95A TPU** for parts marked `TPU`, and **PLA+ or PETG** for all rigid structural parts.

### 1. Torso & Raspberry Pi Cover (`3d_printing_stl/01_torso/`, 6 parts)

| Filename | Qty | Material | Description |
| --- | :---: | :---: | --- |
| `P03_rear_pcb_locker_v1.stl` | 1 | PLA+ / PETG | Arched rear locker bridging over the XT30 battery connector |
| `P15_torso_left_shell_v1.stl` | 1 | PLA+ / PETG | Left torso shell (C1 slot, SW3 switch window, XT30 notch, M2 driver bore) |
| `P25_battery_backpack_v1.stl` | 1 | PLA+ / PETG | Battery & Raspberry Pi backpack (top M2 PCB standoffs & XT30 window) |
| `P26_torso_right_shell_v1.stl` | 1 | PLA+ / PETG | Right torso shell (C2 relief slot & XT30 notch) |
| `P31_trunk_base_v1.stl` | 1 | PLA+ / PETG | Structural trunk base plate |
| `P38_rpi4b_cover_4posts_v1.stl` | 1 | PLA+ / PETG | Raspberry Pi 4B 4-post protective cover |

### 2. Left Leg (`3d_printing_stl/02_left_leg/`, 9 parts)

| Filename | Qty | Material | Description |
| --- | :---: | :---: | --- |
| `P01_ankle_left_v1.stl` | 1 | PLA+ / PETG | Left ankle housing |
| `P04_bearing_roll_left_v1.stl` | 1 | PLA+ / PETG | Left hip-roll bearing link |
| `P08_foot_left_v1.stl` | 1 | PLA+ / PETG | Left foot rigid frame |
| `P10_hip_left_v1.stl` | 1 | PLA+ / PETG | Left hip housing |
| `P16_leg_left_v1.stl` | 1 | PLA+ / PETG | Left shin link (for 16×22×4 bearing) |
| `P28_sole_left_tpu_v1.stl` | 1 | **TPU 95A** | Left non-slip foot sole |
| `P32_upper_leg_left_v1.stl` | 1 | PLA+ / PETG | Left thigh housing |
| `P34_upper_leg_rigidity_plate_left_v1.stl` | 1 | PLA+ / PETG | Left thigh stiffening plate |
| `P36_yaw2roll_left_v1.stl` | 1 | PLA+ / PETG | Left hip yaw-to-roll adapter |

### 3. Right Leg (`3d_printing_stl/03_right_leg/`, 9 parts)

| Filename | Qty | Material | Description |
| --- | :---: | :---: | --- |
| `P02_ankle_right_v1.stl` | 1 | PLA+ / PETG | Right ankle housing |
| `P05_bearing_roll_right_v1.stl` | 1 | PLA+ / PETG | Right hip-roll bearing link |
| `P09_foot_right_v1.stl` | 1 | PLA+ / PETG | Right foot rigid frame |
| `P11_hip_right_v1.stl` | 1 | PLA+ / PETG | Right hip housing |
| `P17_leg_right_v1.stl` | 1 | PLA+ / PETG | Right shin link (for 16×22×4 bearing) |
| `P29_sole_right_tpu_v1.stl` | 1 | **TPU 95A** | Right non-slip foot sole |
| `P33_upper_leg_right_v1.stl` | 1 | PLA+ / PETG | Right thigh housing |
| `P35_upper_leg_rigidity_plate_right_v1.stl` | 1 | PLA+ / PETG | Right thigh stiffening plate |
| `P36_yaw2roll_right_v1.stl` | 1 | PLA+ / PETG | Right hip yaw-to-roll adapter |

### 4. Head & Neck (`3d_printing_stl/04_head_and_neck/`, 13 parts)

| Filename | Qty | Material | Description |
| --- | :---: | :---: | --- |
| `P06_head_shell_bottom_v1.stl` | 1 | PLA+ / PETG | Bottom head shell |
| `P07_face_plate_v1.stl` | 1 | PLA+ / PETG | Front face plate |
| `P12_jaw_v1.stl` | 1 | PLA+ / PETG | Rigid jaw frame (for 10×15×3 bearing) |
| `P14_jaw_soft_tpu_v1.stl` | 1 | **TPU 95A** | Soft lower jaw pad |
| `P18_m12_lens_holder_v1.stl` | 1 | PLA+ / PETG | M12 lens / cosmetic holder |
| `P20_head_motor_support_v1.stl` | 1 | PLA+ / PETG | Head servo mounting bracket |
| `P21_neck_side_a_v1.stl` | 1 | PLA+ / PETG | Neck side linkage plate A |
| `P22_neck_side_b_v1.stl` | 1 | PLA+ / PETG | Neck side linkage plate B |
| `P23_neck_pitch_frame_v1.stl` | 1 | PLA+ / PETG | Neck pitch frame |
| `P24_eyes_v1.stl` | 1 | PLA+ / PETG | Cosmetic eyes |
| `P27_mouth_top_soft_tpu_v1.stl` | 1 | **TPU 95A** | Soft upper mouth pad |
| `P30_head_shell_top_v1.stl` | 1 | PLA+ / PETG | Top head shell |
| `P37_head_yaw_roll_frame_v1.stl` | 1 | PLA+ / PETG | Head yaw/roll gimbal frame |

> `3d_printing_stl/05_reference_non_print/MicroDuck_V1_Baseboard_reference.stl` is a geometric reference of the V1 PCB for slicer clearance inspection only — **do not print**.

---

## 3. Standard Mechanical Hardware BOM & Assembly Sequence

### Standard Hardware BOM
- **Servos**: Unitree S288 brushless smart servo × **15** (Left Leg 5 + Right Leg 5 + Neck/Head 4 + Jaw 1)
- **Thin-Wall Metal Bearings**:
  - `6702` (`16 × 22 × 4 mm`) × **11** (Torso 2 + Left Leg 4 + Right Leg 4 + Head 1)
  - `6700` (`10 × 15 × 3 mm`) × **3** (Head / Jaw)
- **Fasteners**: M2 socket-head cap screws (2 × `M2×6` for mounting the V1 PCB; assorted M2 screws & heat-set inserts for shells and Raspberry Pi cover)
- **Battery**: 3S LiPo pack (reference dimensions `70 × 36 × 22 mm`, XT30 female plug)

### Recommended Torso Assembly Order
1. Mount `MicroDuck_V1_Baseboard` onto the upper M2 standoffs (`H5` / `H4`) of `P25_battery_backpack_v1` using two `M2×6` screws.
2. Route both hip-yaw S288 servo cables through the PCB cutouts and connect `J3`, the rear servo power bodge wire, and the XT30 battery harness.
3. Close `P15_torso_left_shell_v1` and `P26_torso_right_shell_v1` laterally and tighten the M2 fasteners through the enlarged driver bore on `P15`.
4. Install `P03_rear_pcb_locker_v1`, then mount the Raspberry Pi 4B and `P38_rpi4b_cover_4posts_v1`.

---

## 4. Opening the SolidWorks Project

```text
solidworks/
├── MicroDuck_S288_V1_Full_Assembly.SLDASM    # Top-level assembly (SolidWorks 2026+)
├── 01_Subassemblies/                         # 5 modular subassemblies (Torso / Electronics / Head / Legs)
├── 02_Printed_Parts/                         # All 37 individual .SLDPRT printed parts
├── 03_Electronics_And_Payload/               # Baseboard PCB (.SLDPRT + .step), RPi 4B, Battery pack
└── 04_Standard_Hardware/                     # Unitree S288 servo, bearings, M2×6 screw
```

> **Important**: To preserve **zero broken references** in the binary `.SLDASM` assembly files, internal sub-part filenames inside `01_Subassemblies/` through `04_Standard_Hardware/` are kept as originally modeled. Do not rename or move files inside `solidworks/`.
