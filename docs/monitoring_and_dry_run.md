# 零 ROS 原生 C++ 部署、空跑模式与只读网页监控指南

本分支（`feat/no-ros-standalone`）已**完全移除 ROS / catkin 依赖**，全部底层驱动（电机 USB-CDC/CAN、Yesense IMU、Linux 手柄、SocketCAN 电池 BMS、串口 OLED 屏幕）与网页监控均使用纯 C++17 / Python 标准库实现。

---

## 1. 编译（纯 CMake，无需 ROS）

依赖：`cmake`、`g++`（C++17）、`libeigen3-dev`、`libyaml-cpp-dev`；板端 ARM64 自动链接 `librknnrt`。

```bash
bash scripts/build.sh
```

编译产物位于 `build/src/hightorque_rl_inference/`：
- `hightorque_rl_inference`：主 RL 推理与 500 Hz PD 控制程序
- `hightorque_robot_base`：常驻底座守护进程（`can0` 电量 BMS + `/dev/ttyS4` OLED 屏 + `/dev/ttyS7` IMU 转发 + 自动让位只读电机状态读取）
- `hightorque_state_reader`：纯只读电机状态读取器（不发送任何力矩指令）

---

## 2. 启动方式

### 终端 A（可选，推荐常驻）：底座服务 + 网页监控
```bash
bash scripts/run_base.sh
```
打开浏览器访问 `http://<机器人IP>:8765/` 即可实时查看 12 路关节角/速度/力矩、IMU 姿态与录制 CSV；同时机身 OLED 屏幕持续刷新 IP、电池电压与 IMU 状态。

> 若只需单独运行网页监控：`bash monitor/monitor.sh 0.0.0.0 8765`

### 终端 B：启动 RL 推理（默认空跑模式 `--dry-run`）
```bash
# 1) 默认空跑启动（推荐首次上机验证，电机保持卸力）
bash scripts/run_inference.sh

# 2) 一键自动空跑预览（自动执行 3s 复位预览并进入策略空跑）
bash scripts/run_inference.sh --dry-run --auto-dry-run

# 3) 严格空跑锁定（禁止任何方式切换为真实输出）
bash scripts/run_inference.sh --dry-run --lock-dry-run

# 4) 不启动 robot_base 时独立直连 /dev/ttyS7 IMU（auto 模式也会自动回退直连）
bash scripts/run_inference.sh --imu-source serial
```

---

## 3. 控制操作对照表

| 功能 | 键盘（TTY 终端） | 手柄（`/dev/input/js0`） | 本地 UDP 命令（`scripts/send_cmd.sh`） |
| --- | --- | --- | --- |
| 空跑复位预览 / 真实复位 → `STANDBY` | `P` | `X` | `bash scripts/send_cmd.sh reset` |
| 切换 `STANDBY` ↔ `RUNNING` | `R` | `A` | `bash scripts/send_cmd.sh toggle`（或 `run` / `standby`） |
| 显式接管：使能真实输出（重置为 `NOT_READY`） | `9` | `START` | `bash scripts/send_cmd.sh enable` |
| 切回空跑：关闭真实输出（阻尼缓冲后卸力） | `0` | — | `bash scripts/send_cmd.sh disable` |
| 调整速度指令（`RUNNING` 状态） | `W/S`、`A/D`、`Q/E`、`X` 清零 | 左/右摇杆 | `bash scripts/send_cmd.sh vel 0.2 0.0 0.0` |
| 阻尼停机并退出 | `Space` / `Ctrl+C` | `BACK` | `bash scripts/send_cmd.sh stop` |

---

## 4. 本地 UDP 通信端口（替代原 ROS 话题与服务）

| 端口（`127.0.0.1`） | 方向 | 说明 |
| --- | --- | --- |
| `19870` | 推理 / 底座 / state_reader → 网页监控 | JSON 遥测（`state`、`target`、`dry_target`、`enable`、`imu`、`battery`） |
| `19871` | `send_cmd.sh` → 推理进程 | 文本控制指令（`enable` / `reset` / `run` / `vel vx vy dyaw` / `stop`） |
| `19872` | `hightorque_robot_base` → 推理进程 | 二进制高速 IMU 数据帧（避免重复抢占 `/dev/ttyS7`） |
| `19873` | 推理进程 ↔ `hightorque_robot_base` | 串口总线协调 RPC（`acquire` / `release`，自动让出与恢复只读状态读取） |

---

## 5. 离线测试

```bash
# C++ 编译与硬件协议/PolicyCore 单测
bash scripts/build.sh

# Python 监控与 CSV 录制单测
python3 -m unittest discover -s tests -p 'test_*.py' -v
```
