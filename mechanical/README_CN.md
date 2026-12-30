# 机械结构、3D 打印件与 SolidWorks 总装说明（MicroDuck V1 / V2）

<p align="center"><a href="README.md">English</a> | <b>简体中文</b></p>

本目录包含 `MicroDuck S288` 全套可直接切片的 3D 打印 STL（37 个 V1 基础件 + 2 个 **V2 闭合顶壳打印件** + 1 个参考 PCB 模型）以及完整 SolidWorks 2026 总装配工程（76 级联实例，0 特征错误）。

<p align="center">
  <img src="../assets/images/assembly_iso.png" alt="MicroDuck S288 轴测图" width="46%"/>
  <img src="../assets/images/v1_clearance_sections.png" alt="V1 电容/开关/XT30 避让工程剖面" width="50%"/>
</p>

---

## 一、V2 闭合顶壳打印件更新（适配 V2 底板低高度固态电容）

随着 **`MicroDuck V2` 控制底板**将两颗大体积直插电解电容（`Ø10 × H12.5 mm`）更换为低高度贴片固态电容（`RYHV25V150UF6*5`，`Ø6.3 × H5.8 mm`，高度直降 `6.7 mm`），左右躯干壳顶部原本用于让位的两个半圆洞已完全不再需要。我们基于原始未开孔躯干曲面重新生成了 **V2 闭合顶壳打印件**（`P15_torso_left_shell_v2.stl`、`P26_torso_right_shell_v2.stl`）：

- **顶部完全闭合无半圆洞**：外观更平整、壳体结构强度更高；同时完整保留左侧 `SW3` 电源开关窗、后部 `XT30` 缺口与左壳 `Ø6.0/5.2 mm` M2 螺丝刀扩孔通道。
- **全三维 0 干涉实测核验**：对 V2 闭合壳与 V2 底板（含两颗 `Ø6.3 × H5.8 mm` 固态电容，以及极限公差 `Ø6.5 × H6.1 mm`）进行了三维布尔干涉扫描，结果全部为 **`0.000 mm³`**（对比 V1 旧电容在闭合壳内会产生 `144.3 mm³` / `132.7 mm³` 穿模）：
  - **`C1`（左壳内）**：最小竖直间隙 **`+1.50 mm`**（电容中心处 **`+2.47 mm`**，三维最小表面距离 **`1.42 mm`**）。
  - **`C2`（右壳内）**：最小竖直间隙 **`+1.15 mm`**（电容中心处 **`+2.23 mm`**，三维最小表面距离 **`1.08 mm`**）。
- **版本选配指引**：
  - 使用 **V1 底板**（`Ø10 × 12.5 mm` 高电容）→ 打印 `P15_torso_left_shell_v1.stl` 与 `P26_torso_right_shell_v1.stl`；
  - 使用 **V2 底板**（`Ø6.3 × 5.8 mm` 固态电容）→ 打印 **`P15_torso_left_shell_v2.stl`** 与 **`P26_torso_right_shell_v2.stl`**（其余 35 个零件与 V1 完全通用）。

<p align="center">
  <img src="../assets/images/v2_shell_cap_clearance.png" alt="MicroDuck V2 闭合顶壳与 V2 固态电容零干涉对比图" width="96%"/>
</p>

---

## 二、V1 机械结构与底板集成设计特点

面向 15 颗宇树 S288 舵机与 MicroDuck V1 控制底板，V1 结构件已完成全机 70 颗底板器件及运动包络干涉核验（`0.000 mm³`）。

1. **双电解电容让位槽**：因 V1 底板两颗直插电解电容（`C1` 和 `C2`，`Ø10 × 12.5 mm`）体积偏大，左右躯干壳（`P15` 和 `P26`）顶部对应位置均开了 `R = 6.30 mm` 贯通圆弧让位槽，保证顶部与侧向合壳无干涉。后续底板改版优化电容后，外壳将同步收口优化。
2. **左侧电源开关开窗**：左躯干壳（`P15`）侧壁开 `9.0 × 5.5 mm`（`R1.5`）圆角窗口，手指可直接拨动电源开关 `SW3`。
3. **后部 XT30 电源贯通通道**：背包（`P25`）后立板开 `12.4 × 7.5 mm` 窗口，后压条（`P03`）采用上拱桥结构，左右壳后沿同步让位，支持 XT30 母头插拔并自然弯入电池仓。
4. **左壳后上方 M2 螺丝刀通道扩孔**：外段通道扩至 `Ø6.00 mm`、内侧螺帽座扩至 `Ø5.20 mm`，M2 内六角螺丝刀可无阻锁紧左右壳。
5. **双腿清角与树莓派 4B 护盖**：双腿关节座均针对 S288 舵机外形与薄壁金属轴承完成清角修整，背部配套树莓派 4B 四柱保护盖（`P38`）。

> **颈部极限俯仰提示**：在 `neck_pitch ∈ [-90°, +30°]` 常规工作区间内，颈部连杆与 `C1` / `C2` 电容完全零干涉；软件部署限幅建议保持 `neck_pitch ≤ +45°`。

---

## 三、3D 打印零件完整清单（37 件通用/V1 件 + 2 件 V2 闭合顶壳，单位 mm，均已置平 `Z_min = 0`）

推荐打印参数：层高 `0.20 mm`、壁厚 `3~4` 层、填充 `20%~30%` Gyroid。标注 TPU 的柔性件建议使用 `95A TPU`，其余结构件使用 `PLA+` 或 `PETG`。

### 躯干与树莓派护盖（`3d_printing_stl/01_torso/`，V1 6 件 + V2 替换壳 2 件）

| 文件名 | 数量 | 推荐耗材 | 作用与特点 |
| --- | :---: | :---: | --- |
| **`P03_rear_pcb_locker_v1.stl`** | 1 | PLA+ / PETG | 后部上拱桥压条，让开 XT30 插拔通道 |
| **`P15_torso_left_shell_v2.stl`** | 1 | PLA+ / PETG | **【V2 推荐，配 V2 底板】** 躯干左壳闭合顶版（取消 C1 半圆洞，保留 SW3 开关窗、XT30 缺口、M2 扩孔通道） |
| **`P26_torso_right_shell_v2.stl`** | 1 | PLA+ / PETG | **【V2 推荐，配 V2 底板】** 躯干右壳闭合顶版（取消 C2 半圆洞，保留 XT30 缺口与原装 M2 螺柱） |
| **`P15_torso_left_shell_v1.stl`** | 1 | PLA+ / PETG | 【仅配 V1 底板】躯干左壳（含 C1 电容半圆让位槽、SW3 开关窗、XT30 缺口、M2 扩孔通道） |
| **`P26_torso_right_shell_v1.stl`** | 1 | PLA+ / PETG | 【仅配 V1 底板】躯干右壳（含 C2 电容半圆让位槽、XT30 缺口） |
| **`P25_battery_backpack_v1.stl`** | 1 | PLA+ / PETG | 电池与树莓派背包（含上排 M2 底板固定孔与 XT30 窗口） |
| **`P31_trunk_base_v1.stl`** | 1 | PLA+ / PETG | 躯干底部承力连接板 |
| **`P38_rpi4b_cover_4posts_v1.stl`** | 1 | PLA+ / PETG | 树莓派 4B 四柱保护盖 |

### 左腿（`3d_printing_stl/02_left_leg/`，9 件）

| 文件名 | 数量 | 推荐耗材 | 说明 |
| --- | :---: | :---: | --- |
| **`P01_ankle_left_v1.stl`** | 1 | PLA+ / PETG | 左踝关节座 |
| **`P04_bearing_roll_left_v1.stl`** | 1 | PLA+ / PETG | 左髋横滚轴承连杆 |
| **`P08_foot_left_v1.stl`** | 1 | PLA+ / PETG | 左脚掌骨架 |
| **`P10_hip_left_v1.stl`** | 1 | PLA+ / PETG | 左髋关节座 |
| **`P16_leg_left_v1.stl`** | 1 | PLA+ / PETG | 左小腿连杆（适配 `16×22×4` 轴承） |
| **`P28_sole_left_tpu_v1.stl`** | 1 | TPU 95A | 左脚底防滑胶垫 |
| **`P32_upper_leg_left_v1.stl`** | 1 | PLA+ / PETG | 左大腿壳体 |
| **`P34_upper_leg_rigidity_plate_left_v1.stl`** | 1 | PLA+ / PETG | 左大腿加强筋板 |
| **`P36_yaw2roll_left_v1.stl`** | 1 | PLA+ / PETG | 左髋偏航转横滚连接件 |

### 右腿（`3d_printing_stl/03_right_leg/`，9 件）

| 文件名 | 数量 | 推荐耗材 | 说明 |
| --- | :---: | :---: | --- |
| **`P02_ankle_right_v1.stl`** | 1 | PLA+ / PETG | 右踝关节座 |
| **`P05_bearing_roll_right_v1.stl`** | 1 | PLA+ / PETG | 右髋横滚轴承连杆 |
| **`P09_foot_right_v1.stl`** | 1 | PLA+ / PETG | 右脚掌骨架 |
| **`P11_hip_right_v1.stl`** | 1 | PLA+ / PETG | 右髋关节座 |
| **`P17_leg_right_v1.stl`** | 1 | PLA+ / PETG | 右小腿连杆（适配 `16×22×4` 轴承） |
| **`P29_sole_right_tpu_v1.stl`** | 1 | TPU 95A | 右脚底防滑胶垫 |
| **`P33_upper_leg_right_v1.stl`** | 1 | PLA+ / PETG | 右大腿壳体 |
| **`P35_upper_leg_rigidity_plate_right_v1.stl`** | 1 | PLA+ / PETG | 右大腿加强筋板 |
| **`P36_yaw2roll_right_v1.stl`** | 1 | PLA+ / PETG | 右髋偏航转横滚连接件 |

### 头颈部（`3d_printing_stl/04_head_and_neck/`，13 件）

| 文件名 | 数量 | 推荐耗材 | 说明 |
| --- | :---: | :---: | --- |
| **`P06_head_shell_bottom_v1.stl`** | 1 | PLA+ / PETG | 下头壳 |
| **`P07_face_plate_v1.stl`** | 1 | PLA+ / PETG | 面部面板 |
| **`P12_jaw_v1.stl`** | 1 | PLA+ / PETG | 下颌刚性骨架（适配 `10×15×3` 轴承） |
| **`P14_jaw_soft_tpu_v1.stl`** | 1 | TPU 95A | 下颌软唇垫 |
| **`P18_m12_lens_holder_v1.stl`** | 1 | PLA+ / PETG | M12 镜头/装饰座 |
| **`P20_head_motor_support_v1.stl`** | 1 | PLA+ / PETG | 头部舵机支架 |
| **`P21_neck_side_a_v1.stl`** | 1 | PLA+ / PETG | 颈部侧连杆 A |
| **`P22_neck_side_b_v1.stl`** | 1 | PLA+ / PETG | 颈部侧连杆 B |
| **`P23_neck_pitch_frame_v1.stl`** | 1 | PLA+ / PETG | 颈部俯仰框架 |
| **`P24_eyes_v1.stl`** | 1 | PLA+ / PETG | 眼部装饰件 |
| **`P27_mouth_top_soft_tpu_v1.stl`** | 1 | TPU 95A | 上嘴软垫 |
| **`P30_head_shell_top_v1.stl`** | 1 | PLA+ / PETG | 上头壳 |
| **`P37_head_yaw_roll_frame_v1.stl`** | 1 | PLA+ / PETG | 头部偏航/横滚支架 |

> `3d_printing_stl/05_reference_non_print/MicroDuck_V1_Baseboard_reference.stl` 为底板几何轮廓参照体，仅用于切片软件对照干涉，不需要打印。

---

## 四、标准机械件 BOM 与装机顺序

### 核心标准件清单

- **舵机**：15 × 宇树 Unitree S288 无刷数字舵机（左腿 5、右腿 5、颈/头 4、下颌 1）。
- **金属薄壁轴承**：11 × `6702`（`16 × 22 × 4 mm`）与 3 × `6700`（`10 × 15 × 3 mm`）。
- **紧固件**：M2 内六角螺丝若干（底板固定使用 2 × `M2×6`，树莓派与护盖/躯干外壳使用 M2 螺丝与热熔螺母）。
- **电池**：3S 锂电池（参考尺寸 `70 × 36 × 22 mm`，带 XT30 母头）。

### 躯干推荐装机顺序

1. 将 `MicroDuck_V1_Baseboard` 用 2 颗 `M2×6` 螺丝固定在 `P25_battery_backpack_v1` 上排螺柱（`H5` / `H4`）。
2. 穿过左右髋偏航 S288 舵机信号线并接好 `J3`、背面舵机供电飞线与电池 `XT30` 线束。
3. 将 `P15_torso_left_shell_v1` 与 `P26_torso_right_shell_v1` 从左右两侧水平合拢，通过左壳扩孔通道锁紧 M2 螺丝。
4. 安装后拱桥压条 `P03_rear_pcb_locker_v1`，最后固定树莓派 4B 与四柱保护盖 `P38_rpi4b_cover_4posts_v1`。

---

## 五、SolidWorks 工程打开说明

```text
solidworks/
├── MicroDuck_S288_V1_Full_Assembly.SLDASM    # 总装配体入口（SolidWorks 2026+）
├── 01_Subassemblies/                         # 5 个模块化子装配体（躯干/电子件/头颈/左腿/右腿）
├── 02_Printed_Parts/                         # 37 个独立打印件 .SLDPRT
├── 03_Electronics_And_Payload/               # 底板 PCB (.SLDPRT + .step)、树莓派 4B、电池包
└── 04_Standard_Hardware/                     # S288 舵机、轴承、M2×6 螺丝
```

> **重要提示**：为保证 SolidWorks 二进制装配体（`.SLDASM`）打开时零断链，`01_Subassemblies/` 至 `04_Standard_Hardware/` 内部子零件保留了原始建模内部文件名，请勿手动重命名或移动子目录结构。
