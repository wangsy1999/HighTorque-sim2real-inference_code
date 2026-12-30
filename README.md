# HighTorque Mini Pi Sim2Real Deployment (`pi_deploy`)
# 高擎机电 Mini Pi 强化学习推理框架（对齐 `g1_deploy` 架构 · 零 ROS 原生版）

---

## 目录结构（除底层 `hardware/` 外全面对齐 `wangsy1999/g1_deploy`）

```text
.
├── CMakeLists.txt             # 顶层统一 CMake（零 ROS / catkin）
├── pi                         # 统一命令行入口（对齐 ./g1）
├── hardware/                  # Mini Pi 底层硬件驱动（STM32 USB-CDC 电机、Yesense IMU、BMS、OLED、手柄）
├── common/                    # 公共基础层（AsyncLog、LoopScheduler、PolicyWorker、ObservationHistory、
│                              #   ControlSafety、ControlSignals、ResetTrajectory、JointMap、UDP、MonitorPublisher）
├── apps/
│   ├── locomotion/            # 行走策略控制器（对齐 apps/dwaq/：grouped JSON 配置、models/、options/policy/controller）
│   ├── base/                  # 常驻底座守护进程（BMS + OLED + IMU 广播 + 自动让位只读电机监控）
│   ├── monitor/               # 零依赖只读网页关节/IMU 监控与 CSV 录制
│   └── simulation/            # MuJoCo Sim2Sim 验证（复用同一份纯 C++ PolicyCore）
├── scripts/                   # 兼容转发脚本
├── docs/
└── tests/                     # C++ 与 Python 离线单元测试
```

---

## 1. 系统依赖与编译

```bash
sudo apt-get update
sudo apt-get install -y build-essential cmake pkg-config libeigen3-dev libyaml-cpp-dev python3
./pi build
```

- **ARM64（RK3588）**：自动启用 `-DPLATFORM_ARM` 并链接 `librknnrt`
- **x86_64 开发机**：自动关闭 RKNN 链接，编译全部模块并运行 C++ 单元测试（`ctest`）
- 离线单元测试：
  ```bash
  ./pi build
  bash apps/simulation/build.sh
  python3 -m unittest discover -s tests -p 'test_*.py' -v
  ```

---

## 2. 统一入口 `./pi`（对齐 `./g1`）

```bash
# 上机前自检（零力矩输出）
./pi check                    # 离线验策略维度与零位目标
./pi joystick /dev/input/js0  # 只读检查手柄轴与按键
./pi read-only                # 只读检查电机与 IMU 健康度

# 真机运行
./pi base                     # 终端 1：常驻底座（BMS + OLED + IMU 转发 + 自动让位只读监控）
./pi monitor                  # 终端 2：网页监控 http://<robot-ip>:8765
./pi real                     # 终端 3：RL 行走控制器（默认安全空跑 dry_run）

# 外部命令行发送指令
./pi cmd reset
./pi cmd run
./pi cmd vel 0.2 0.0 0.0
./pi cmd stop

# MuJoCo Sim2Sim 仿真验证
./pi sim
```

### 控制操作与安全门禁（对齐 `g1_deploy`）

| 操作 | 键盘 | 手柄 | UDP CLI |
| --- | --- | --- | --- |
| 空跑 / 实机复位 → `STANDBY` | `P` | `X` | `./pi cmd reset` |
| 切换 `STANDBY` ↔ `RUNNING` | `R` | `A` | `./pi cmd toggle`（或 `run` / `standby`） |
| 显式接管：进入实机阻尼等待 | `9` | `START` | `./pi cmd enable` |
| 切回空跑（阻尼缓冲后卸力） | `0` | — | `./pi cmd disable` |
| 速度调节（`RUNNING`） | `W/S/A/D/Q/E`、`X` 清零 | 左/右摇杆 | `./pi cmd vel 0.2 0.0 0.0` |
| 阻尼停机并退出 | `Space` / `Ctrl+C` | `BACK` | `./pi cmd stop` |

- 接管（`9/Start`）与进策略（`R/A`）前强制检查**摇杆已回中**；
- 实机进入 `RUNNING` 前强制检查**实测关节角在站姿容差（`0.35 rad`）内（`nearPose`）**；
- 神经网络推理运行在独立 `PolicyWorker` 邮箱线程中，带 **3 周期看门狗（60 ms）** 与实机超周期保护。

---

## 3. 配置与本地 UDP 端口约定（`127.0.0.1`）

- 策略与硬件运行配置统一位于 [apps/locomotion/config/pi_locomotion.json](apps/locomotion/config/pi_locomotion.json)（与 `g1_locomotion.json` 同款 `observations` / `actions` / `commands` / `hardware` / `runtime` 分组结构）。
- 底层电机拓扑参数位于 [hardware/config/12dof_STM32H730_pi_lubancat_params.yaml](hardware/config/12dof_STM32H730_pi_lubancat_params.yaml)。

| 端口 | 方向 | 协议 | 用途 |
| --- | --- | --- | --- |
| `19870` | `pi_locomotion` / `pi_base` → `apps/monitor` | JSON | 网页监控遥测 |
| `19871` | `./pi cmd` → `pi_locomotion` | UTF-8 文本 | 外部控制命令 |
| `19872` | `pi_base` → `pi_locomotion` | 二进制 `ImuUdpPacket` | 高速 IMU 广播 |
| `19873` | `pi_locomotion` ↔ `pi_base` | UDP RPC (`acquire`/`release`) | 电机串口总线互斥交接 |

更多细节参阅 [docs/monitoring_and_dry_run.md](docs/monitoring_and_dry_run.md)。
