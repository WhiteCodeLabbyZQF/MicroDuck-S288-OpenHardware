# MicroDuck V1 树莓派上位机通信与控制包

<p align="center"><a href="README.md">English</a> | <b>简体中文</b></p>

面向 MicroDuck V1 底板（CH32V203）的树莓派 4B Python 上位机，通过单条 UART（`/dev/ttyAMA0 @ 921600 bps`）实现全 14/15 颗宇树 S288 舵机与板载 ICM-42670-P IMU 的 50 Hz 同步闭环读写、姿态解算、安全保护联锁与台架测试。

---

## 目录结构

```text
raspberry_pi_host/
├── microduck_host/
│   ├── __init__.py            # 包入口（PEP 562 延迟导入 PolicyBank/PolicyRunner，免强制 onnxruntime）
│   ├── protocol.py            # 0xAA 0x55 二进制帧编解码、CRC16-CCITT、S288 物理量定点数换算
│   ├── config.py              # host_config 与 calibration.json 校验加载
│   ├── baseboard_client.py    # /dev/ttyAMA0 同步读写、断帧重同步、上下文退出自动上锁
│   ├── imu_estimator.py       # ICM-42670-P 物理量换算与四元数互补滤波姿态解算
│   ├── axis_check.py          # 机身前倾交互式 IMU 坐标轴方向校验
│   ├── terminal.py            # 交互终端 ANSI 心跳与键盘事件读取
│   ├── motion_keys.py         # 50 Hz 键盘步态与站立微调闭环控制器（含多重安全门禁）
│   ├── policy_runner.py       # 可选 ONNX 策略推理接口（SHA-256 校验 + 53D 观测 + LPF/25 Hz 陷波）
│   └── controller.py          # 可选闭环 RL 控制器（monitor / stand / walk）
├── config/
│   ├── baseboard_rl.json      # 闭环 RL 串口、IMU 旋转矩阵与安全阈值模板
│   └── keyboard.json          # 键盘控制与板载 U4 IMU 安装方向配置（[-Ys, -Xs, -Zs]）
├── scripts/
│   ├── verify_link.py         # 链路握手、全舵机在线扫描与 >=50 Hz 速率压测
│   ├── calibrate_imu_bias.py  # 静止 5 秒陀螺仪零偏标定与重力矢量核验
│   ├── run_rl.py              # monitor / stand / walk 闭环入口（默认只读零力矩）
│   ├── check_axes_pc.py       # PC 端 SSH 远程触发 IMU 方向校验
│   ├── keyboard_pc.py         # PC 端前台键盘 GUI 发送器（支持环境变量指定 HOST/USER/HOSTKEY）
│   ├── deploy_keys.py         # SFTP 原子部署脚本
│   ├── export_motion.py       # 轨迹导出工具
│   ├── fit_transitions.py     # 翻滚/起身过渡拟合工具
│   └── replay_keys.py         # MuJoCo 离线安全复核脚本
├── tests/
│   ├── test_keyboard.py       # 键盘租约、急停、防误触发、站立补偿单元测试
│   └── test_motion.py         # 动作锁存、电压/限位/IMU 守卫单元测试
├── keys.sh                    # 树莓派键盘控制启动入口
└── run_duck.sh                # 树莓派链路验证 / IMU 标定 / 闭环启动入口
```

---

## 快速上手（树莓派 4B）

确保树莓派已启用硬件串口 `/dev/ttyAMA0`（关闭串口登录控制台，必要时禁用蓝牙映射 `dtoverlay=disable-bt`），安装依赖 `pyserial`、`numpy`（若使用 ONNX 模式另装 `onnxruntime`）：

```bash
# 1. 验证底板握手、在线舵机 ID 与 200 帧批量同步吞吐率
./run_duck.sh verify --frames 200

# 2. 将机器人竖直静止放置，标定板载 ICM-42670-P 陀螺仪零偏并核验重力方向 [0, 0, -1]
./run_duck.sh calibrate-imu --seconds 5 --save --mark-verified

# 3. 交互式前倾校验 IMU 俯仰方向（校验通过后写入 keyboard.json）
./keys.sh --axes

# 4. 只读零力矩预览（不使能电机力矩，实时查看全部关节角、电压、温度与姿态）
./keys.sh
```

### 环境变量配置（PC 端远程工具 `keyboard_pc.py` / `deploy_keys.py`）

```powershell
$env:MICRODUCK_PI_HOST = "192.168.1.100"
$env:MICRODUCK_PI_USER = "pi"
# 可选：锁定树莓派 Ed25519 公钥（Base64），未设置时默认使用系统 known_hosts 校验
$env:MICRODUCK_PI_HOSTKEY_ED25519 = "<base64-ed25519-host-key>"
```

---

## 运行单元测试（PC 端无硬件即可执行）

```bash
PYTHONPATH=. python -m unittest discover -s tests -v
```
