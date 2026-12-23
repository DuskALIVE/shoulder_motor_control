# 肩关节助力外骨骼 · MPC + PID 分层控制系统 (`exo_control`)

面向《面向过顶作业的肩关节助力外骨骼》算法与电控实现，采用 **双进程分层架构**：
- **下层 C++ 200 Hz 实时守护进程**（`daemon_cpp/`）：独占 `/dev/ttyUSB0` 宇树 `GO-M8010-6`，运行 200 Hz 抗饱和 PID + MIT 前馈混合控制 + 分级安全看门狗（异常 ≤0.5 s 斜坡阻尼缓停并锁 `FAULT`）。
- **上层 Python 50 Hz 智能控制大脑**（`brain_py/`）：读取 `/dev/ttyAMA0` 九轴 IMU（自适应 `dt`，同时兼容当前 10 Hz 27 字段帧与后续重烧 100 Hz 精简帧），运行 **两点+慢抬自动轴向标定**、**无磁力计互补滤波**、**四态意图识别状态机**、**纯 NumPy 约束 QP-MPC**、**SSH 快捷键 CLI**、**局域网 Web 监控面板（`:8080`）** 与 **CSV 日志**。

## 目录结构
- `config/default_config.json`：台架与装机参数（重力矩、绳驱传动比、状态机阈值、MPC 权重、三模式 PID 参数）
- `daemon_cpp/`：C++ 200 Hz 电机 + PID + 看门狗守护进程（支持 `--sim` 无硬件仿真与宇树实机 SDK）
- `brain_py/`：Python 上层标定、姿态解算、意图识别、QP-MPC、UDP 客户端、Web 面板与 CLI
- `firmware_esp32/`：100 Hz ESP32 QMI8658 高速固件草稿与 `arduino-cli` 烧录脚本
- `scripts/`：同步编译、全仿真、实机 IMU + 仿真电机、实机全硬件启动脚本
- `tests/test_exo_control.py`：核心算法与 C++↔Python UDP 全链路闭环单元测试

## 快速使用

### 1. 本地无硬件全链路仿真（Mac / 树莓派均可）
```bash
chmod +x scripts/*.sh firmware_esp32/flash_esp32.sh
./scripts/run_sim_all.sh
```
浏览器打开 `http://127.0.0.1:8080/` 可查看实时波形并操作标定/切档/急停。

### 2. 一键同步到树莓派并编译宇树实机守护进程
```bash
./scripts/sync_to_pi.sh
```

### 3. 树莓派安全首测（实机 `/dev/ttyAMA0` IMU + 仿真电机）
```bash
ssh appendix41@192.168.43.211
cd ~/exo_control && ./scripts/run_pi_live_imu_sim_motor.sh
```
局域网电脑/手机打开 `http://192.168.43.211:8080/`，先按 `c`（或网页按钮）做一次 **两点上下限幅标定**，再按 `e` 使能验证。

### 4. 树莓派实机电机联调（确认 24 V 与机械固定后）
```bash
cd ~/exo_control && ./scripts/run_pi_real_hardware.sh
```
默认进入 `bench_track` 台架无载跟随模式且处于 `READY` 零力矩待机；支持在线切换：
- `bench_track`（台架无载跟随，防飞车）
- `bench_torque_feel`（台架缩放助力 + 虚拟阻尼与软限位，可手握轴感受助力与缓降）
- `exo_coupled`（阶段二装机绳驱耦合模式，对应报告 16.5 N·m 级助力曲线）

## 快捷键说明（SSH 终端）
| 按键 | 功能 |
|---|---|
| `Space` | 软件急停（0.3 s 斜坡阻尼缓停并锁 `FAULT`） |
| `e` / `d` | 使能控制 / 卸力待机 |
| `r` | 故障复位并安全重新采零 |
| `z` | 电机重新采零 |
| `c` / `Enter` | 开始标定（下限 0°） / 确认上限位 |
| `0` / `1` / `2` / `3` | 切换助力档位（0% / 40% / 70% / 100%） |
| `m` | 切换运行模式（台架跟随 / 台架手感 / 装机耦合） |
| `+` / `-` | 调节缓降目标速度（30 ~ 90 °/s） |
| `q` | 安全卸力并退出 |
