<div align="center">

# ROSLander Jetson Nav

**Hiwonder ROSLander 实机工程升级包（Jetson Nano · Ubuntu 18.04 · ROS Melodic）**

[English](README.md) | [简体中文](README_CN.md)

[![CI](https://github.com/aputongrena/roslander-jetson-nav/actions/workflows/ci.yml/badge.svg)](https://github.com/aputongrena/roslander-jetson-nav/actions/workflows/ci.yml)
[![Portfolio](https://img.shields.io/badge/Portfolio-aputongrena.github.io-10B981)](https://aputongrena.github.io/)
[![Live Demo](https://img.shields.io/badge/Live_Demo-Nav_Lab-0EA5E9)](https://aputongrena.github.io/demos/nav-lab/)
![Platform Jetson Nano](https://img.shields.io/badge/Platform-Jetson_Nano_(4GB)-76B900?logo=nvidia&logoColor=white)
![ROS Melodic](https://img.shields.io/badge/ROS-Melodic_(Ubuntu_18.04)-22314E?logo=ros&logoColor=white)
![Python 2.7 / 3.6](https://img.shields.io/badge/Python-2.7_%7C_3.6-3776AB?logo=python&logoColor=white)
![Tests](https://img.shields.io/badge/pytest-49_passed_(offline)-2EA043)
![License MIT](https://img.shields.io/badge/License-MIT-blue.svg)

</div>

面向 Hiwonder ROSLander 麦轮实机的**独立隔离升级包（`roslander_upgrade`）**，所有自定义代码均部署于 `/home/ubuntu/custom_ws/src/roslander_upgrade`，**绝不修改原厂 `~/ros_ws/src`**。

本仓库整合了 **8 大桌面功能模块 + 1 个纯只读一键硬件自检工具 + 1 个 5 Hz 轻量深度热力图节点**、**纯离线零外链 FPV 网页驾驶舱 2.1 赛博版（`8889` 端口，内置 `fpv_cockpit_server.py` 安全模式控制 API）**、逐模块 **安全审计报告**（[`docs/SAFETY_AUDIT.md`](docs/SAFETY_AUDIT.md)）、**2m 直线开环 vs IMU 闭环实测对比数据**，以及可完全脱离 Jetson / ROS 离线运行的 **`pytest` 单元测试（49 条）与 GitHub Actions CI**。

> **在线演示：** 访问 [个人作品集主页](https://aputongrena.github.io/) 或在线体验配套的 [6 算法路径规划实验室](https://aputongrena.github.io/demos/nav-lab/)（FPV 网页驾驶舱需在 Jetson Nano 实机 `:8889` 端口离线运行）。

---

## 核心功能模块

| 编号 | 模块名称 | 核心文件 | 亮点说明 |
| :---: | :--- | :--- | :--- |
| **0** | 电池电量查看 | `scripts/show_battery.py` | 纯只读 3S 锂电池电压监控（`10.5–12.6 V`），2 秒刷新 + 过期提醒 |
| **1** | 原厂开环直线测试 | `scripts/straight_test.py` | 预检通过后 3-2-1 倒计时，CSV 记录，退出连发 5 轮零速急刹 |
| **2** | IMU 航向闭环保持 | `scripts/heading_hold_node.py` | 基于 IMU `angular_velocity.z` 的限幅 PD 纠偏 + `0.5 s` 静默看门狗 |
| **3** | 防撞抗扰动演示 | `launch/heading_hold.launch` | 叠加 `±π` 前向雷达急停（`< 0.38 m` 刹停，`> 0.48 m` 滞回恢复） |
| **4** | 麦轮全向自主导航 | `launch/mecanum_navigation.launch` | 封装原厂导航，`drive_type:=omni` + 麦轮优化 TEB / costmap 参数 |
| **5** | TensorRT YOLOv5n + 深度追踪 | `scripts/yolo_depth_tracker_node.py` | 复用原厂 `YoLov5TRT`，7×7 中值深度定距，`±π` 前向 `< 0.35 m` 禁行 |
| **6** | 皮克斯台灯 3D 盯人互动 | `scripts/pixar_arm_tracker_node.py` | 平滑阻尼 PD 腕部视觉伺服；底盘锁零；浮点秒级 `duration` 舵机协议 |
| **7** | **FPV 网页驾驶舱 2.1** | `web/fpv_cockpit.html`、`scripts/fpv_cockpit_server.py` | 纯离线（`8889`）：安全远程 AI 启停 API、`92 / 65` 画质切换、雷达、罗盘、硬限位滑条 |
| **8** | **一键只读硬件自检** | `scripts/hardware_self_check.py` | 零 Publisher 4 秒体检：电量、`/scan`、`/imu`、RGB 帧率、内存、磁盘、端口 |
| **9** | **5 Hz 深度彩色热力图** | `scripts/depth_colormap_node.py` | 纯只读 5 Hz 伪彩色（`0.3–3.5 m` 近暖远冷）；无订阅者跳过渲染 |

---

## 硬件与 ROS 系统架构图

```mermaid
flowchart LR
    subgraph HW["Hiwonder ROSLander（Jetson Nano 4 GB）"]
        MCU["ros_robot_controller\n（麦轮底盘 + 总线舵机 + IMU + 电池）"]
        LIDAR["RPLIDAR S2L\n（倒装 180°：rpy=0 0 pi）"]
        CAM["Orbbec Gemini 深度相机\n（640x480 RGB + Depth）"]
    end

    subgraph FACTORY["原厂 Bringup（~/ros_ws/src · 只读不改）"]
        BR["start_app_node.service\n（rosmaster :11311）"]
        WVS["web_video_server (:8080)\nMJPEG /stream 与 /snapshot"]
        RB["rosbridge_websocket (:9090)\n原生 WebSocket JSON"]
        JUP["jupyter-lab (:8888)\n原厂保留端口"]
    end

    subgraph UPGRADE["roslander_upgrade（~/custom_ws/src）"]
        HH["heading_hold_node.py\n（IMU PD + ±π 前向急停）"]
        YT["yolo_depth_tracker_node.py\n（TensorRT FP16 + 深度定距）"]
        PA["pixar_arm_tracker_node.py\n（SetBusServoState 浮点时长）"]
        SC["hardware_self_check.py\n（纯只读一键体检）"]
        DC["depth_colormap_node.py\n（5 Hz 只读深度热力图）"]
        HTTP["fpv_cockpit_server.py (:8889)\n安全模式 API + 纯离线托管"]
    end

    subgraph UI["操作端浏览器（电脑 / 手机）"]
        FP["FPV 驾驶舱 2.1 赛博版\n模式 API | 画质 92/65 | 雷达 | 罗盘 | 舵机"]
    end

    MCU --> BR
    LIDAR -->|"/scan（±π = 正前方）"| HH
    LIDAR -->|"/scan（±π = 正前方）"| YT
    LIDAR -->|"/scan"| SC
    MCU -->|"/imu, /ros_robot_controller/battery"| HH
    MCU -->|"/imu, /ros_robot_controller/battery"| SC
    CAM -->|"/gemini_camera/*"| YT
    CAM -->|"/gemini_camera/rgb/image_raw"| PA
    CAM -->|"/gemini_camera/rgb/image_raw"| SC
    CAM -->|"/gemini_camera/depth/image_raw"| DC
    DC -->|"/roslander_upgrade/depth_colormap"| WVS
    CAM --> WVS
    HH -->|"/cmd_vel"| MCU
    YT -->|"/cmd_vel"| MCU
    PA -->|"bus_servo/set_state\n（仅限 ID 1/2/3/4/5/10）"| MCU
    BR <--> RB
    HTTP --> FP
    WVS -->|"MJPEG + /snapshot (ACAO:*)"| FP
    RB <-->|"WS :9090（速度/舵机/雷达/IMU/电量）"| FP
```

### 实机硬件安全红线

- **绝不修改原厂代码**：所有扩展均位于 `/home/ubuntu/custom_ws/src/roslander_upgrade`，原厂 `~/ros_ws/src` 保持零改动。
- **舵机协议与 ID 6 硬隔离**：必须使用 `/ros_robot_controller/bus_servo/set_state`（**浮点秒级 `duration`**），严禁使用会将时长截断为整数的 `/servo_controllers/port_id_1/multi_id_pos_dur`，**严禁向未映射的 6 号舵机发令**。
- **合法舵机硬限位**：

| 舵机 ID | 关节功能 | 硬限位脉宽 | 安全参考位 |
| :---: | :--- | :---: | :--- |
| `1` | 底座偏航 (Pan) | `[220, 780]` | home `500` |
| `2` | 肩部 (Shoulder) | `[600, 820]` | home `765` |
| `3` | 肘部 (Elbow) | `[0, 250]` | home `15` |
| `4` | 腕部俯仰 (Tilt) | `[220, 590]` | 抬头观望 `440` *（原厂 `init.d6a` 为 `150`）* |
| `5` | 腕部旋转 (Roll) | `[300, 700]` | home `500` |
| `6` | **未映射禁用** | **严禁发令** | **已硬锁禁** |
| `10` | 夹爪 (Gripper) | `[200, 700]` | 张开 `260` / 闭合 `660` |

---

## 实测结果：2m 直线开环 vs IMU 航向闭环纠偏

实机测试条件：`0.20 m/s × 10.0 s`（名义行驶 `~2.0 m`，`20 Hz` 采样）。6 组原始实测 CSV 已随仓库保存在 [`data/straight_test/`](data/straight_test/)，可通过 [`scripts/plot_heading_comparison.py`](scripts/plot_heading_comparison.py) 一键复现绘图。

![开环 vs IMU 航向闭环直线偏航角对比](assets/heading_hold_comparison.png)

*对比图核心标注：**开环末端偏航 `+3.84°` vs 闭环末端 `-0.03°`，稳态最大偏航偏差下降 `-81.8%`**。*

| 轮次 | 控制模式 | 样本数 | 末端偏航 (°) | 全程最大 `\|偏航\|` (°) | 稳态 `t ≥ 2 s` 最大 `\|偏航\|` (°) | 稳态 `t ≥ 2 s` RMS (°) | 里程计距离 (m) |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| `#1` | `open_loop`（开环） | 202 | `-1.57` | `1.68` | `1.68` | `0.87` | `1.990` |
| `#2` | `open_loop`（开环） | 202 | `-6.07` | `6.36` | `6.36` | `4.36` | `1.991` |
| `#3` | `open_loop`（开环） | 202 | `+6.91` | `6.91` | `6.91` | `1.46` | `1.983` |
| `#4` | `open_loop`（开环） | 202 | `+3.84` | `4.01` | `4.01` | `3.09` | `1.986` |
| **`#1`** | **`heading_hold`（闭环）** | 202 | **`+0.58`** | `1.09` | **`0.68`** | **`0.28`** | `1.988` |
| **`#2`** | **`heading_hold`（闭环）** | 202 | **`-0.03`** | `1.10` | **`0.49`** | **`0.22`** | `1.975` |

> **口径透明说明**：若对全部 6 组 CSV 取稳态（`t ≥ 2.0 s`）最大偏航**均值**，4 组开环均值为 `4.74°`（含 `#3` 末尾干扰跳变），2 组闭环均值为 `0.59°`（下降 **87.6%**）；稳态 RMS 由 `2.45°` 降至 `0.25°`。由于实机原始 `/imu` 姿态四元数为全零，测试脚本自动启用陀螺仪 `z` 轴角速度积分回退（`imu_corrected_gyro_integration_fallback`）。

---

## 工程避坑复盘

### 1. RPLIDAR S2L 倒装 `180°`（车头正前方是 `±π rad`，不是 `0 rad`）
- **根因**：原厂 URDF（`roslander_description/urdf/roslander.urdf.xacro` 第 135–139 行）中 `lidar_joint` 设有 `rpy="0 0 3.14159265358979"`。如果沿用惯性写法判断 `|angle| <= half`，激光防撞其实是在“**看车尾**”，正前方障碍完全盲区！
- **解法**：前向扇区统一判定为 `abs(normalize_angle(angle)) >= math.pi - half`，并过滤 `<= range_min (0.15 m)` 的机身近场噪声。FPV 驾驶舱 2.1 极坐标雷达执行 `bodyAngle = normAngle(sensorAngle + Math.PI)`，将 **`±π rad` 严格朝上标为 `FRONT`**。
- **额外发现**：历史本地暂存备份仍停留在旧版 `0 rad`，本次从实机拉取核实后确认实机运行版已修复为 `±π rad`，切忌用旧暂存目录反向覆盖实机。

### 2. 总线舵机 `duration` 整数截断（`0.08 s → 0 ms` 猛甩）
- **根因**：旧接口 `/servo_controllers/port_id_1/multi_id_pos_dur` 底层对 `duration` 执行 `int()` 截断，视觉追踪的小时长指令 `0.08 s` 会变成 `0 ms` 全速猛甩，容易损伤齿轮与相机支架。
- **解法**：直接向 `/ros_robot_controller/bus_servo/set_state` 发布 `SetBusServoState`（浮点秒级 `duration`），并在前端/节点中严格执行分 ID 硬限位与 ID 6 隔离。

### 3. 4 GB 统一内存、Melodic 双 Python 与 `8889` 端口规划
- **内存预算**：Jetson Nano 总内存 `3.9 GiB`，开机带 `start_app_node`、`jupyter-lab`、`rosbridge`、`web_video_server` 后可用约 `1.6 GiB`。模块 5（YOLOv5n 追踪）和模块 6（皮克斯台灯）均加载 TensorRT + `pycuda`，**切勿同时开启**；新增 `hardware_self_check.py` 对 RGB 仅读取分辨率元数据（零图像拷贝）。
- **端口规划**：`8888` 被原厂 `jupyter-lab` 占用；`8080` 为 `web_video_server`（注意 Melodic 版本不解码 `%2F`，话题必须直传字面 `/`）；`9090` 为 `rosbridge_websocket`；离线驾驶舱固定使用 **`8889`** 端口。
- **双版本兼容**：ROS Melodic 默认 `Python 2.7.17`，而 TensorRT 节点运行在 `Python 3.6.9`；`hardware_self_check.py` 已实现 `2.7 / 3.6+` 双兼容。

---

## FPV 网页驾驶舱 2.1 赛博版

单文件纯离线托管（[`web/fpv_cockpit.html`](web/fpv_cockpit.html) + [`scripts/fpv_cockpit_server.py`](scripts/fpv_cockpit_server.py)），**零外部 CDN、零字体外链、零公网依赖**，自适应桌面端与手机横/竖屏：

### v2.1 新特性
- **安全远程 AI 启停 API（`scripts/fpv_cockpit_server.py`）**：纯 Python 3 标准库多线程后端，提供 `GET /api/mode/status`、`POST /api/mode/start`、`POST /api/mode/stop`：
  - **防命令注入与静态安全**：严格通过固定白名单 `MODE_SPECS` 查表启停（禁用 `shell=True`，零用户输入拼接），屏蔽路径穿越、关闭目录列表并限制请求体不超过 `4096 B`；
  - **互斥锁与 600 MB 内存守卫**：对 5 号（YOLOv5n 追人）与 6 号（皮克斯台灯盯人）启用 `trt_ai` 互斥保护，且可用内存 `< 600 MB` 时拒绝启动；
  - **停机三帧零速刹车**：停止模式前先连续发布 3 帧零速 `/cmd_vel`，再优雅终止子进程组；服务启动时不自动拉起任何 AI 模式或发令。
- **5 Hz 近暖远冷深度热力图节点（`scripts/depth_colormap_node.py`）**：兼容 Python `2.7 / 3.6+`，订阅 `/gemini_camera/depth/image_raw` 并以 `5 Hz` 限频映射 `0.3–3.5 m` 深度（**近暖色红黄 → 远冷色蓝紫**，无效 `0`/NaN/Inf 严格置黑）；无订阅者自动跳过渲染，零底盘/舵机发布器。
- **高清 92 / 省流 65 画质切换**：图传栏一键切换 **高清 `92`（默认）** 与 **省流 `65`** MJPEG 画质，兼顾局域网清晰度与无线链路流畅度。

### 驾驶舱核心能力

- **2D 极坐标激光雷达 Canvas**：`±π rad` 朝上标为 `FRONT`，高亮 `±15°` 扇区，带 **`0.35 m` 红色危险圈 / `0.60 m` 琥珀警戒圈**，支持 `1.5 / 2.5 / 4.0 m` 量程切换。
- **IMU 实时航向罗盘仪表**：订阅 `/imu`，自动兼容四元数（`QUAT`）与陀螺仪积分回退（`GYRO`），支持一键归零参考角。
- **MJPEG 画面一键截帧下载**：优先调用 `web_video_server:8080/snapshot`（实测带 `Access-Control-Allow-Origin: *`），并保留 Canvas 降级方案。
- **硬限位机械臂微调滑条**：仅渲染并允许 ID `1 / 2 / 3 / 4 / 5 / 10`（显式硬锁禁 ID `6`），带浮点秒时长滑条、`安全归位`（`ID4=440`）与 `收拢待命`（钳制在 `ID4=220`）。
- **断连 / 切后台自动急停保护**：`ws.onclose`、`ws.onerror`、`blur`、`visibilitychange (hidden)` 自动清空输入、取消动作序列、三连发零速，并弹出红色安全锁定横幅，需手动确认后才能解除。

---

## 离线测试与实机部署

### 1. 运行离线单元测试（无需 Jetson / ROS / GPU）

```bash
python -m pytest -v tests/
```

共 **49 项**离线测试（通过 AST 提取真实算法逻辑，耗时 `< 1.1 s`），覆盖 `±π` 雷达扇区过滤、PD 航向保持与防撞滞回、`/scan` 超时 Fail-Safe 与丢目标即停、舵机协议与 ID 6 底层拦截、皮克斯机械臂三段招手状态机、`hardware_self_check.py` 纯只读 AST 断言、`fpv_cockpit_server.py` 白名单/互斥/600 MB 内存守卫 API、`depth_colormap_node.py` 归一化与限频逻辑，以及 `fpv_cockpit.html` 零外链 / ES5 兼容校验。每次 push/PR 由 [`.github/workflows/ci.yml`](.github/workflows/ci.yml) 自动执行。

### 2. 实机部署指南（仅操作 `custom_ws`）

```bash
# 绝不修改 ~/ros_ws/src
mkdir -p ~/custom_ws/src
# 将仓库源码同步至 ~/custom_ws/src/roslander_upgrade
cd ~/custom_ws && catkin_make
source ~/custom_ws/devel/setup.bash

# 覆盖驾驶舱前先备份旧版
cp ~/custom_ws/src/roslander_upgrade/web/fpv_cockpit.html \
   ~/custom_ws/src/roslander_upgrade/web/fpv_cockpit.v1.bak.html

# 执行纯只读一键硬件自检（不发任何电机/舵机指令）
python2 ~/custom_ws/src/roslander_upgrade/scripts/hardware_self_check.py --duration 4

# 在 8889 端口托管离线 FPV 驾驶舱 2.1（含安全 AI 模式控制 API）
FPV_PORT=8889 bash ~/custom_ws/src/roslander_upgrade/scripts/run_fpv_cockpit.sh
# 浏览器访问: http://<小车IP>:8889/fpv_cockpit.html
```

---

## 开源协议

基于 [MIT License](LICENSE) 开源。详细安全审计结论与下一阶段加固路线图见 [`docs/SAFETY_AUDIT.md`](docs/SAFETY_AUDIT.md)。
