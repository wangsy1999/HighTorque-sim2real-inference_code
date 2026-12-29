# ROS-Independent MuJoCo Sim2Sim (Shared C++ PolicyCore + `uv`)

本目录提供**完全不依赖 ROS、也不依赖 conda** 的 Mini Pi 12-DoF MuJoCo Sim2Sim 验证工具，底层直接编译并调用与实机 ROS 节点**完全同源的 C++ 核心库** `PolicyCore`（`src/hightorque_rl_inference/src/policy_core.cpp`），统一复用：
- 同一份 YAML 配置（`src/hightorque_rl_inference/config_example.yaml`）
- 同一份观测构建、47×5 `term-major` 历史堆叠与 `history_backfill`
- 同一份 `smoothstep` 平滑复位、状态机、`policy_to_rbt_map`、`action_scale`、倾角保护与 PD 力矩计算
- 对应的 `.onnx` 策略（自动匹配 `policy_name` 同名 `.onnx`，或通过 `--onnx` 指定）

## 1. 首次准备环境（纯 `uv`，无需 conda / ROS）

```bash
# 1) 编译纯 C++ 核心库并运行 C++ 单元测试
bash sim2sim/build.sh

# 2) 创建独立 uv 虚拟环境（sim2sim/.venv）
uv sync --project sim2sim
```

## 2. 启动 Sim2Sim

```bash
# 默认：交互式手动控制（机器人以站立 STANDBY 姿态启动，直接在 3D 窗口按键控制）
bash sim2sim/run.sh

# 手动控制 + 免 ROS 网页关节与 IMU 监控（浏览器访问 http://127.0.0.1:8765/，支持 CSV 录制）
bash sim2sim/run.sh --monitor

# 自动进入 RUNNING 并以 0.3 m/s 行走
bash sim2sim/run.sh --auto-run --vx 0.3

# 无头模式快速回归验证 10 秒
bash sim2sim/run.sh --headless --auto-run --vx 0.3 --duration 10
```

> 说明：`sim2sim/run.sh` 在 Wayland + XWayland 桌面下会自动优先走 X11，避免 GLFW Wayland `libdecor` 与窗口定位告警（如需强制 Wayland 可设 `SIM2SIM_USE_WAYLAND=1`）。

## 3. 手动控制按键说明

### 方式 A：直接聚焦在 MuJoCo 3D 窗口按键（避开 MuJoCo 自带快捷键冲突）
| 按键 | 功能 |
| --- | --- |
| `Enter` / 小键盘 `Enter` | 切换 **`STANDBY` <-> `RUNNING`** |
| 方向键 `↑` / `↓`（或 `I` / `K`、小键盘 `8` / `2`） | 前进 / 后退 `vx ± 0.1 m/s`（在 `STANDBY` 下会自动切进 `RUNNING`） |
| 方向键 `←` / `→`（或 `J` / `L`、小键盘 `4` / `6`） | 左右平移 `vy ± 0.1 m/s` |
| `U` / `O`（或小键盘 `7` / `9`） | 左转 / 右转 `vyaw ± 0.1 rad/s` |
| `X`（或小键盘 `5`） | 速度清零（原地踏步/停住） |
| `B` | 将机器人重新摆正回初始站立姿态（`STANDBY`） |
| `M` | 从当前姿态执行 `smoothstep` 平滑复位 -> `STANDBY` |
| `N` | 阻尼卸力退回 `NOT_READY` |
| `Esc` | 退出 |

### 方式 B：聚焦在终端窗口按键
支持 `R`/`Enter`（切换运行）、`W/S/A/D/Q/E`（控速）、`X`（清零）、`P`（复位）、`B`（重置姿态）、`0`（卸力）、`Space`（退出）。

### 方式 C：直连 Xbox 360 手柄（`/dev/input/js0`，免 ROS）
插入手柄即可自动识别，键位与实机一致：`A` 切换 `STANDBY<->RUNNING`、`X` 复位、`START`/`Y` 重置站立、`BACK` 阻尼卸力、左摇杆 `vx/vy`、右摇杆 `vyaw`。
