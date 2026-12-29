# HighTorque Sim2Real RL Inference (Zero-ROS Standalone)
# 高擎机电 Mini Pi 强化学习推理框架（零 ROS 独立原生版）

[中文](#中文) | [English](#english)

---

## 中文

### 项目简介

本分支（`feat/no-ros-standalone`）是一个**完全不依赖 ROS / catkin** 的纯 C++17 / Python 强化学习 Sim2Real 推理与硬件控制栈，适用于高擎机电（HighTorque Robotics）Mini Pi 12-DoF 人形机器人（RK3588 + STM32H730 CANboard）。

所有硬件通信驱动均基于官方 [`livelybot_hardware_sdk`](https://github.com/HighTorque-Robotics/livelybot_hardware_sdk) 协议原生重写：

- **电机驱动**（`hardware/motor_driver.{h,cpp}`）：POSIX 串口 `/dev/ttyACM*` @ 4,000,000 bps，`0xF7` + CRC8 + CRC16-CCITT 协议，支持自动 USB VID/PID 识别（`0xCAF1`/`0xCAE1`）及安全有界退出（彻底修复原 SDK 析构线程死锁）
- **Yesense IMU 驱动**（`hardware/yesense_imu.{h,cpp}`）：串口 `/dev/ttyS7` @ 460800 bps，原生 `0x59 0x53` 帧解析与 ZYX 四元数输出
- **Linux 手柄输入**（`hardware/joystick_input.{h,cpp}`）：直接读取 `/dev/input/js0`（`<linux/joystick.h>`），支持热插拔重连
- **电池 BMS 采集**（`hardware/power_bms.{h,cpp}`）：Linux SocketCAN (`can0`) 直读电压/电流/温度
- **串口 OLED 显示**（`hardware/oled_display.{h,cpp}`）：串口 `/dev/ttyS4` @ 115200 bps 显示实时电量与图标
- **本地环回 UDP 通信**（`telemetry_udp.h`）：替代 ROS 话题/服务，连接常驻底座、RL 推理、网页监控与 CLI 命令工具
- **只读网页监控与 CSV 录制**（`monitor/joint_monitor.py`）：仅依赖 Python 3 标准库
- **MuJoCo Sim2Sim 验证**（`sim2sim/`）：复用同一份纯 C++ `PolicyCore`（`policy_core.{h,cpp}`）

### 系统依赖

无需安装任何 ROS 包，仅需标准 Linux 开发库：

```bash
sudo apt-get update
sudo apt-get install -y build-essential cmake pkg-config libeigen3-dev libyaml-cpp-dev python3
```

### 编译与离线测试

```bash
bash scripts/build.sh
```

- 在 **ARM64（RK3588）** 上自动启用 `-DPLATFORM_ARM` 并链接 `src/hightorque_rl_inference/lib/librknnrt.so`
- 在 **x86_64 开发机** 上自动关闭 RKNN 链接，编译全部驱动/可执行文件并运行 C++ 协议单元测试（`ctest`）
- Python 监控与录制单元测试：
  ```bash
  python3 -m unittest discover -s tests -p 'test_*.py' -v
  ```
- MuJoCo Sim2Sim 验证见 [sim2sim/README.md](sim2sim/README.md)

### 真机运行流程

1. **启动常驻底座守护进程**（电池 BMS + OLED 电量显示 + IMU 广播 + 自动让出总线的只读关节状态读取器）：
   ```bash
   bash scripts/run_base.sh
   ```
2. **启动只读网页监控**（浏览器访问 `http://<robot-ip>:8080`）：
   ```bash
   bash monitor/monitor.sh
   ```
3. **启动 RL 推理进程**（默认空跑 `dry_run: true`，自动向底座请求独占电机总线，退出时安全 `MODE_STOP` 并自动归还总线）：
   ```bash
   bash scripts/run_inference.sh
   # 常用参数示例：--dry-run / --real / --auto-dry-run / --imu-source serial
   ```
4. **键盘 / 手柄 / UDP CLI 控制**：
   - 终端按键：`e` 允许实机输出、`d` 切回空跑、`r` 复位到 STANDBY、`g` 切换 RUNNING/STANDBY、`Space` 急停卸力、`w/s/a/d/q/e` 或手柄摇杆发速度
   - 外部命令行发送指令：
     ```bash
     bash scripts/send_cmd.sh reset
     bash scripts/send_cmd.sh run
     bash scripts/send_cmd.sh vel 0.2 0.0 0.0
     bash scripts/send_cmd.sh stop
     ```

### 本地环回 UDP 端口约定（`127.0.0.1`）

| 端口 | 方向 | 协议 | 用途 |
|------|------|------|------|
| `19870` | 推理 / state_reader -> `joint_monitor.py` | JSON | 网页监控遥测（关节角、速度、目标、IMU、状态机、错误） |
| `19871` | `send_cmd.sh` -> `hightorque_rl_inference` | UTF-8 文本 | 外部控制命令（`enable`/`disable`/`reset`/`run`/`standby`/`stop`/`vel vx vy dyaw`） |
| `19872` | `hightorque_robot_base` -> `hightorque_rl_inference` | 二进制 `ImuUdpPacket` | Yesense IMU 实时姿态与角速度广播 |
| `19873` | `hightorque_rl_inference` <-> `hightorque_robot_base` | UDP RPC (`acquire`/`release`) | 电机 USB-CDC 总线互斥交接 |

更多空跑、实机接管与监控细节请参阅 [docs/monitoring_and_dry_run.md](docs/monitoring_and_dry_run.md)。

---

## English

### Overview

The `feat/no-ros-standalone` branch removes all ROS / catkin dependencies and provides a pure C++17 + Python standard-library Sim2Real stack for HighTorque Mini Pi 12-DoF humanoids (RK3588 + STM32H730 CANboard), natively implementing the protocols from [`livelybot_hardware_sdk`](https://github.com/HighTorque-Robotics/livelybot_hardware_sdk).

### Build & Test

```bash
sudo apt-get install -y build-essential cmake pkg-config libeigen3-dev libyaml-cpp-dev python3
bash scripts/build.sh
python3 -m unittest discover -s tests -p 'test_*.py' -v
```

### Run

```bash
# Terminal 1: resident base daemon (BMS + OLED + Yesense IMU + auto-yielding state reader)
bash scripts/run_base.sh

# Terminal 2: read-only web monitor (http://<robot-ip>:8080)
bash monitor/monitor.sh

# Terminal 3: RL inference (defaults to safe dry-run)
bash scripts/run_inference.sh
```

See [docs/monitoring_and_dry_run.md](docs/monitoring_and_dry_run.md) and [sim2sim/README.md](sim2sim/README.md) for full details.
