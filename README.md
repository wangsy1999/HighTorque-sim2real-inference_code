# HighTorque Mini Pi Sim2Real Deployment (`pi_deploy`)
# 高擎机电 Mini Pi 强化学习推理框架（对齐 `g1_deploy` 架构 · 零 ROS 原生版）

[![License: MITNC-1.1](https://img.shields.io/badge/License-MITNC--1.1-red.svg)](LICENSE)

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

# 真机运行（./pi real 未检测到 pi_base 时会自动拉起）
./pi base                     # 终端 1（可选）：常驻底座（BMS + OLED + IMU 转发 + 空闲只读监控）
./pi monitor                  # 终端 2（可选）：网页监控 http://<robot-ip>:8765
./pi real                     # 终端 3：RL 行走控制器（默认安全空跑 dry_run）

# MuJoCo Sim2Sim 仿真验证
./pi sim
```

### 控制操作与安全门禁（对齐 `g1_deploy`）

| 操作 | 键盘 | 手柄 |
| --- | --- | --- |
| 空跑 / 实机复位 → `STANDBY` | `P` | `X` |
| 切换 `STANDBY` ↔ `RUNNING` | `R` | `A` |
| 显式接管：进入实机阻尼等待 | `9` | `START` |
| 切回空跑（阻尼缓冲后卸力） | `0` | — |
| 速度调节（`RUNNING`） | `W/S/A/D/Q/E`、`X` 清零 | 左/右摇杆 |
| 阻尼停机并退出 | `Space` / `Ctrl+C` | `BACK` |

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
| `19872` | `pi_base` → `pi_locomotion` | 二进制 `ImuUdpPacket` | 高速 IMU 广播 |
| `19873` | `pi_locomotion` ↔ `pi_base` | UDP RPC (`ping`/`acquire`/`release`) | 底座存活检测与电机总线交接 |

更多细节参阅 [docs/monitoring_and_dry_run.md](docs/monitoring_and_dry_run.md)。

### 模型控制桌面 Console

在有桌面的主机上运行，使用 PyQt5、matplotlib 和 numpy。启动脚本优先使用
`common/console/.venv`，也可通过 `CONSOLE_PYTHON` 指定 Python。首次安装可执行

```bash
uv venv common/console/.venv --python 3.13
uv pip install --python common/console/.venv/bin/python -r common/console/requirements.txt
```

```bash
./pi mc sim               # 默认同时打开 MuJoCo 和控制台
./pi mc sim --no-console  # 只打开 MuJoCo
./pi console              # 独立打开，等价于 ./pi mc console
```

默认按 `apps/model_control/config/pi_model_control.json` 的关节顺序显示。
控制台接收本机 UDP 19870 遥测，向本机 UDP 19871 发命令。网页监控和
Console 使用同一遥测端口，请二选一。实机命令端口只监听机器人本机，
在电脑上直接运行 Console 不会自动连接机器人。仿真退出后控制台保持打开。

控制页默认 **控制 OFF**，点到 **ON** 后该页才接收按键。仿真按
`p` 复位，等动作完成后按 `w` 行走或 `t` 进入 WBC。其他按键有
`i` 逆运动学、`s` 正弦测试、`x` 速度清零、`9` 使能、`0` 禁用、
空格停止控制程序。实机上 `9` 会请求真实输出。关闭窗口或切换到 OFF
只关闭本窗口的按键控制，不会停止机器人。没有映射参考工程的 `r=learn`，
当前模型控制器没有这个模式。

表格的 tau_des 为控制器目标总力矩，非 MIT 前馈值或电机实测值。
数据页可以打开 CSV 绘图。无桌面联调测试使用独立的 UDP 回环端口

```bash
common/console/.venv/bin/python common/console/test_console.py
```
