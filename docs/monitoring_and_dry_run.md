# 关节实时监控与空跑模式使用指南

参考 [wangsy1999/g1_deploy](https://github.com/wangsy1999/g1_deploy) 的安全设计，本项目新增 **空跑模式（Dry-Run）** 与 **只读网页关节监控 + CSV 录制**。

---

## 1. 空跑模式（Dry-Run）与安全接管

### 设计原则
- **默认空跑启动**：`config_example.yaml` 与 `standalone_pi.launch` / `hightorque_rl_inference.launch` 默认设置 `dry_run: true`。节点启动后处于 `output_enabled = false` 状态，**500 Hz 底层 PD 线程保持 `DIRECT_RELAXED`（仅读取电机反馈，不下发任何力矩或位置指令）**，从执行层隔离真实电机控制。
- **全流程真实推理预览**：空跑期间仍实时读取 `livelybot_serial::robot` 电机反馈与 `/imu/data`（并发布实测关节状态到 `/hightorque_rl/monitor/state` 供网页监控订阅），完整构建 47×5（235 维 term-major）观测向量、运行 RKNN 策略并计算平滑复位/策略目标，但目标仅发布到监控遥测话题 `/hightorque_rl/monitor/dry_run_target`。
- **显式接管且清空历史**：只有在用户显式触发接管（键盘 `9`、手柄 `LT+RT+RB` 或 `control_cmd: enable`）且传感器数据新鲜、全部数值有限时，才会启用真实输出；接管瞬间会**清空所有空跑状态并强制退回 `NOT_READY`**，必须重新执行复位（`P` / `LT+RT+START`）才能进入 `STANDBY` / `RUNNING`，绝不沿用空跑目标。
- **空跑锁定开关**：设置 `allow_real_output:=false` 时，节点严格锁定在空跑模式，拒绝任何真实输出接管请求。

### 启动方式

```bash
# 1) 默认空跑启动（推荐首次上机验证）
roslaunch hightorque_rl_inference hightorque_rl_inference.launch

# 2) 一键自动空跑预览（无需手柄/键盘，自动执行 3s 复位预览并进入策略空跑）
roslaunch hightorque_rl_inference hightorque_rl_inference.launch dry_run:=true auto_dry_run:=true

# 3) 严格空跑锁定（禁止任何方式切换为真实输出）
roslaunch hightorque_rl_inference hightorque_rl_inference.launch dry_run:=true allow_real_output:=false

# 4) 交互终端启动（支持键盘 9/0/P/R/WASD/QE/X/Space 单键控制）
rosrun hightorque_rl_inference hightorque_rl_inference_node _dry_run:=true

# 5) 直接允许真实输出启动（保留原流程：仍需先复位再切 RUNNING）
roslaunch hightorque_rl_inference hightorque_rl_inference.launch dry_run:=false
```

### 控制操作对照表

| 功能 | 键盘（`rosrun` TTY 终端） | 手柄（`/joy`） | ROS 话题（`~/control_cmd`） |
| --- | --- | --- | --- |
| 空跑复位预览 / 真实复位 -> `STANDBY` | `P` | `LT + RT + START` | `reset` |
| 切换 `STANDBY` <-> `RUNNING` | `R` | `LT + RT + LB` | `toggle`（或 `run` / `standby`） |
| 显式接管：使能真实输出（重置为 `NOT_READY`） | `9` | `LT + RT + RB` | `enable` |
| 切回空跑：关闭真实输出（短暂阻尼保护后卸力） | `0` | `LT + RT + BACK` | `disable` |
| 调整速度指令（`RUNNING` 状态） | `W/S`、`A/D`、`Q/E`、`X` 清零 | `/cmd_vel` | `/cmd_vel` |
| 停止并退出 | `Space` / `Ctrl+C` | — | `stop` |

示例（在 `roslaunch` 无 TTY 且无手柄时通过命令行控制空跑）：
```bash
# 开始空跑复位预览（2 秒后进入 STANDBY）
rostopic pub -1 /hightorque_rl_inference_node/control_cmd std_msgs/String "data: 'reset'"

# 进入策略空跑 RUNNING
rostopic pub -1 /hightorque_rl_inference_node/control_cmd std_msgs/String "data: 'run'"

# 确认无误后显式使能真实输出（自动清空空跑状态并退回 NOT_READY，需再次 reset）
rostopic pub -1 /hightorque_rl_inference_node/control_cmd std_msgs/String "data: 'enable'"
```

---

## 2. 只读网页关节监控与 CSV 录制

监控后端仅订阅 ROS 话题，**绝不创建任何发布者、绝不发送运动控制指令**，页面也不提供控制按钮。

### 启动监控（独立终端运行）

```bash
# 方式 A：直接运行脚本（默认监听 0.0.0.0:8765，支持同网段电脑浏览器访问）
bash monitor/monitor.sh 0.0.0.0 8765

# 方式 B：直接调用 Python（仅需 Python 3.8+ 与 ROS1 rospy，无 Flask/FastAPI 等额外 Web 依赖）
python3 monitor/joint_monitor.py \
  --config src/hightorque_rl_inference/config_example.yaml \
  --host 0.0.0.0 --port 8765 --rate 50 --record-dir "$HOME/logs"

# 方式 C：通过 roslaunch 启动
roslaunch hightorque_rl_inference joint_monitor.launch host:=0.0.0.0 port:=8765
```

浏览器打开 `http://<机器人IP>:8765/`（本机为 `http://127.0.0.1:8765/`）。

### 页面功能
- **状态总览**：控制端 Enable（`OFF · 空跑` / `ON` / `OFF` / `—`）、控制器状态（`NOT_READY` / `RESETTING` / `STANDBY` / `RUNNING`）、速度指令、关节数、监控时间、最大跟踪误差、数据年龄。
- **Base IMU (`/imu/data`)**：姿态 RPY、角速度、加速度、四元数（w, x, y, z）与机体坐标系重力投影 `projected_gravity`；超过 500 ms 自动标记过期。
- **关节表与 20 秒实时曲线**：支持关键字搜索、弧度/角度切换、多关节同时勾选绘图、暂停显示；实线为实测值，同色虚线为空跑预览目标或真实下发目标。
- **后台 CSV 数据记录**：
  - 点击顶部「开始新记录」开始异步落盘，默认保存至 `~/logs/hightorque-monitor-*.csv`（UTF-8 BOM，固定 SI 单位）。
  - 独立写盘线程 + 有界队列（2000 帧），每秒 `flush/fsync`；可用空间不足 100 MB 拒绝开始，写入中低于 10 MB 自动停止。
  - 关闭/刷新浏览器不影响后台记录；停止记录后可直接在页面下载 CSV。

### 遥测 ROS 话题

| 话题 | 消息类型 | 说明 |
| --- | --- | --- |
| `/hightorque_rl/monitor/state` | `sensor_msgs/JointState` | 机器人实测关节角、速度与反馈力矩（机器人坐标系，rad / rad·s⁻¹ / Nm） |
| `/hightorque_rl/monitor/enable` | `sensor_msgs/JointState` | `position[i]` 为 1.0/0.0 使能状态，`header.frame_id` 为状态名，`velocity[0..2]` 为当前速度指令 |
| `/hightorque_rl/monitor/target` | `sensor_msgs/JointState` | 真实输出模式下的目标关节角（机器人坐标系，rad） |
| `/hightorque_rl/monitor/dry_run_target` | `sensor_msgs/JointState` | 空跑模式下的预览目标关节角（机器人坐标系，rad） |

### HTTP 接口
- `GET /`：网页界面
- `GET /api/joints`：当前关节、IMU、状态与使能快照 JSON
- `GET /api/stream`：SSE 实时数据流
- `GET /api/recordings`：CSV 录制状态与文件列表
- `POST /api/recordings/start` / `POST /api/recordings/stop`：开始/停止 CSV 录制（仅接受同源 JSON 请求）
- `GET /api/recordings/download?name=<filename>`：下载已完成保存的 CSV 文件

---

## 3. 离线单元测试

无需连接机器人或安装 ROS 即可验证监控、空跑目标切换、IMU 解算、HTTP API 与 CSV 录制：

```bash
python3 -m unittest discover -s tests -p 'test_*.py' -v
```
