# 零 ROS 原生部署、空跑模式与网页监控指南（`g1_deploy` 风格）

本项目已全面对齐 `wangsy1999/g1_deploy` 的目录与控制框架（保留 Mini Pi 专属 `hardware/` 底层驱动），全栈零 ROS / catkin 依赖。

---

## 1. 编译与自检

```bash
./pi build
```

编译产物位于 `build/`：
- `build/pi_locomotion`：主 RL 行走推理与 500 Hz PD 控制器（内置异步 `PolicyWorker` + `AsyncLog` + 安全门禁）
- `build/pi_base`：常驻底座守护进程（`can0` BMS + `/dev/ttyS4` OLED + `/dev/ttyS7` IMU 转发 + 内置自动让位只读电机监控线程）

上机前只读自检（均不发送力矩指令）：
```bash
./pi check                    # 离线验模型维度与零位目标
./pi joystick /dev/input/js0  # 只读检查手柄输入
./pi read-only                # 只读检查 IMU 与电机健康度
```

---

## 2. 启动流程

### 终端 A（常驻底座 + 网页监控）
```bash
bash scripts/run_base.sh
# 或分开启动：
# ./pi base
# ./pi monitor 0.0.0.0 8765
```
浏览器访问 `http://<机器人IP>:8765/` 查看 12 路关节角/速度/力矩、IMU 姿态与录制 CSV。

### 终端 B（RL 行走控制器，默认 `--dry-run`）
```bash
./pi real                               # 默认空跑启动（推荐）
./pi real --dry-run --auto-dry-run      # 一键自动空跑预览
./pi real --dry-run --lock-dry-run      # 严格空跑锁定
./pi real --imu-source serial           # 独立直连 /dev/ttyS7 IMU
```

---

## 3. 安全门禁（对齐 `g1_deploy`）

- `9/Start` 接管与 `R/A` 进入策略前，必须确保手柄摇杆已回中；
- 接管后立即进入阻尼等待并清空空跑预览，必须按 `P/X` 重新从实测位姿复位；
- 实机进入 `RUNNING` 前强制校验 `nearPose(0.35 rad)`，确保实测关节角已到达站姿附近；
- 策略推理运行在独立 `PolicyWorker` 线程中，带 **3 周期看门狗（60 ms）** 与实机单步超时保护，异常自动阻尼卸力。

---

## 4. 离线测试

```bash
./pi build
bash apps/simulation/build.sh
python3 -m unittest discover -s tests -p 'test_*.py' -v
```
