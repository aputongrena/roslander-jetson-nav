# `roslander_upgrade` 全仓安全审计报告

- **审计对象**：Hiwonder ROSLander（Jetson Nano 4 GB / Ubuntu 18.04 / ROS Melodic / `Python 2.7.17` & `Python 3.6.9`）
- **源码来源**：实机 `/home/ubuntu/custom_ws/src/roslander_upgrade` 只读快照（2026-12-26 拉取，28 项源码文件 + 8 个桌面 `.desktop` 入口）
- **审计原则**：**仅静态审计与纯只读探测**，不修改原厂 `~/ros_ws/src`，不自动驱动任何电机、轮子或舵机。
- **分级定义**：
  - **P0（严重 / 高危）**：可能导致碰撞失控、向未授权/越界舵机发令、或关键安全护栏失效。
  - **P1（重要 / 中危）**：断连误动作、4 GB RAM 内存压力/OOM 风险、异常退出残留进程、端口冲突或跨版本失效。
  - **P2（改进 / 低危）**：工程卫生、安装清单、参数余量与可读性问题。

---

## 一、8 大功能模块与支撑文件覆盖清单

| 模块编号 | 功能名称 | 关键源码 / 配置 / 入口 | 控制对象 | 最高风险等级 |
| :---: | :--- | :--- | :--- | :---: |
| **0** | 电池电压查看 | `scripts/show_battery.py`、`desktop/Battery_Status.desktop` | 纯只读（`/ros_robot_controller/battery`） | **P2** |
| **1** | 原厂开环直线测试 | `scripts/straight_test.py`、`scripts/run_test_open_loop.sh`、`desktop/Test1_OpenLoop.desktop` | 底盘 `/cmd_vel`（硬限幅 `0.25 m/s`） | **P1** |
| **2** | IMU 航向保持闭环 | `scripts/heading_hold_node.py`、`launch/heading_hold.launch`、`scripts/run_test_heading_hold.sh`、`desktop/Test2_HeadingHold.desktop` | 底盘 `/cmd_vel_raw → /cmd_vel` | **P0**（已修复） |
| **3** | 防撞抗扰动演示 | `scripts/heading_hold_node.py`（`enable_obstacle_stop=true`）、`scripts/run_test_smart_demo.sh`、`desktop/Test3_SmartDemo.desktop` | 底盘 + `/scan` 前向急停 | **P0**（已修复） |
| **4** | 麦轮全向自主导航 | `launch/mecanum_navigation.launch`、`config/mecanum_teb_params.yaml`、`config/mecanum_costmap_params.yaml`、`scripts/run_omni_navigation.sh`、`desktop/Test4_OmniNavigation.desktop` | `move_base` 全向导航 + RViz | **P1** |
| **5** | TensorRT YOLOv5n + 深度 3D 追踪 | `scripts/yolo_depth_tracker_node.py`、`launch/yolo_depth_tracker.launch`、`scripts/run_yolo_tracker.sh`、`desktop/Test5_YoloTracker.desktop` | 底盘 `/cmd_vel` + TensorRT 推理 | **P0**（已修复） |
| **6** | 皮克斯台灯 3D 盯人互动 | `scripts/pixar_arm_tracker_node.py`、`launch/pixar_arm_tracker.launch`、`scripts/run_pixar_arm.sh`、`desktop/Test6_PixarArm.desktop` | 机械臂总线舵机（底盘锁零） | **P0**（已修复） |
| **7** | 离线 FPV 网页驾驶舱（8889） | `web/fpv_cockpit.html`（v2.0）、`scripts/run_fpv_cockpit.sh`、`scripts/autostart_fpv_cockpit.sh`、`desktop/Test7_FPVCockpit.desktop` | WebSocket `9090` 遥控底盘 + 舵机 | **P0**（已在 v2.0 修复） |
| 支撑 | 构建与息屏辅助 | `CMakeLists.txt`、`package.xml`、`scripts/autostart_dpms_120s.sh` | 无直接控制 | **P2** |
| **新增** | **一键只读硬件自检** | `scripts/hardware_self_check.py`、`desktop/Hardware_SelfCheck.desktop` | 纯只读体检（零 Publisher） | **PASS** |

> **关键发现（本地旧暂存漂移预警）**：本地历史暂存目录中的 `heading_hold_node.py` 与 `yolo_depth_tracker_node.py` 仍停留在**旧版 `0 rad` 前向判定**（未适配 RPLIDAR S2L 倒装 `180°`），而**实机当前运行版本已修正为 `±π rad`**。严禁将旧暂存目录反向覆盖回实机。

---

## 二、核心安全维度总评

| 审计维度 | 实机基线评价 | 关键证据与说明 |
| :--- | :---: | :--- |
| **急停优先级** | ⚠️ 需加强 | `straight_test.py` 与 `run_*.sh` 退出/信号路径均会连发 5 轮零速并兜底 `/cmd_vel` + `/controller/cmd_vel`；但 `heading_hold_node.py` 无独立 `/estop` 订阅，仅依靠 `vx=0` 或 `0.5 s` 超时发送**单次**零速；`fpv_cockpit.html` v1 断连后未清空摇杆/按键状态（v2.0 已修复）。 |
| **控制超时 / 断连看门狗** | ⚠️ 局部失效 | `heading_hold_node.py` 的 `watchdog_callback` 超时 `0.5 s` 后仅发送 1 次零速且不校验 `/scan` 新鲜度；`yolo_depth_tracker_node.py` 在目标丢失 `< 0.8 s` 内继续沿用 `last_twist` 往前走，且无 `/scan` 断流检测。 |
| **舵机硬限位与 ID 6 隔离** | ⚠️ 需加固 | 全部自定义代码均正确采用 `/ros_robot_controller/bus_servo/set_state`（浮点秒级 `duration`），未使用会截断为整数的 `multi_id_pos_dur`，且未见向 ID 6 发令的硬编码；但 `pixar_arm_tracker_node.py` 的 `build_servo_msg()` 未拦截 ID 6 与分 ID 限位，v1 驾驶舱把 ID 4 下限放宽至 `150`（v2.0 已收紧为 `[220, 590]` 并硬锁 ID 6）。 |
| **RPLIDAR S2L `±π` 方向** | ✅ 实机已修 | 实机 URDF `roslander.urdf.xacro` 第 135–139 行确认 `lidar_joint` 为 `rpy="0 0 3.14159265358979"`；实机版 `heading_hold_node.py`、`yolo_depth_tracker_node.py`、`fpv_cockpit.html` 均已使用 `±π rad` 与 `range_min=0.15 m`。 |
| **4 GB RAM 防 OOM** | ⚠️ 偏紧 | Jetson Nano 总内存 `3.9 GiB`，开机带 `start_app_node` + `jupyter-lab` + `rosbridge` + `web_video_server` 后仅剩约 `1.6 GiB` 可用；`yolo_depth_tracker_node.py` 申请两路 `buff_size=2**24`（共 32 MB）缓冲且未做可用内存预检，模块 5 与模块 6 同时加载 TensorRT 存在 OOM 风险。 |
| **Python 2.7 / 3.6 兼容** | ⚠️ 混用 | 见第六节兼容矩阵：`straight_test.py` 为纯 Py2.7（`open(..., "wb")` 写 CSV 在 Py3 会抛 `TypeError`）；两个 TensorRT 节点为纯 Py3.6；新增 `hardware_self_check.py` 已实现 Py2.7 / Py3.6+ 双兼容。 |

---

## 三、分级问题清单与修复建议

### P0（严重 / 高危）

#### `P0-01`：`web/fpv_cockpit.html` v1 中 ID 4 下限为 `150` 且缺少 ID 6 显式黑名单
- **位置**：`web/fpv_cockpit.html`（v1 基线 `SERVO_LIMITS[4] = [150, 590]`）
- **风险**：原厂 `init.d6a` 立正姿态使用 `ID4=150`，但运行态安全硬限位基准为 `[220, 590]`（对齐 `pixar_arm_tracker_node.py` 的 `tilt_min=220`）。允许手动任意下发 `150` 增加腕部相机碰触机身风险。
- **状态**：**已在 FPV 驾驶舱 v2.0 修复**——硬限位严格锁定为 `1:[220,780], 2:[600,820], 3:[0,250], 4:[220,590], 5:[300,700], 10:[200,700]`；所有微调滑条与预设按钮均经过 `clampServoPose()` 统一钳制并显式拦截 `ID 6` 与任意未授权 ID；“安全归位”使用抬头姿态 `ID4=440`，“收拢待命”钳制到 `ID4=220`。

#### `P0-02`：`scripts/heading_hold_node.py` 激光雷达断流/无回波时采用 Fail-Open（放行运动）
- **位置**：`scripts/heading_hold_node.py`（`_front_is_blocking()`、`_front_is_clear()`、`watchdog_callback()`）
- **风险**：
  1. 若 `/scan` 从未到达或前向扇区全为 `NaN/inf`，`front_distance` 为 `None`，`_front_is_blocking()` 直接返回 `False` 并放行前进，`_front_is_clear()` 返回 `True`。
  2. 未记录 `last_scan_time`——若激光雷达在 `0.22 m/s` 行进途中掉线，节点会永远沿用上一次“安全距离”缓存。
  3. `watchdog_callback()` 仅发**一次**零速 `Twist` 即置位 `zero_timeout_sent=True`，单次消息丢失无法补发，且会重置 `obstacle_stopped = False`。
- **修复状态**：**✅ 已修复（2026-12-26，本地 + 实机同步）**——新增 `last_scan_time` 与 `scan_timeout=0.5 s` 校验，`_front_is_blocking()` 在 `/scan` 缺失、超时或无有效前向点时改为 Fail-Safe（安全拦停而非放行），`_front_is_clear()` 同步要求 `/scan` 新鲜有效；`watchdog_callback()` 超时时连续发送 `3` 帧零速 `Twist` 刹车并保留 `obstacle_stopped` 锁存；已补充离线 `pytest` 单测回归。

#### `P0-03`：`scripts/yolo_depth_tracker_node.py` 目标短暂丢失仍延续速度，且缺少 `/scan` 新鲜度校验
- **位置**：`scripts/yolo_depth_tracker_node.py`（`_compute_control()` 与 `run()` 中 `lost-hold` 分支）
- **风险**：
  1. 目标丢失 `< loss_timeout (0.8 s)` 期间，节点反复重发 `self.last_twist`，若之前正在前冲则会盲跑最多 `0.8 s`。
  2. `_compute_control()` 仅在 `self.front_distance is not None` 时才拦停前进；雷达断流或未就绪时防撞保护静默旁路。
- **修复状态**：**✅ 已修复（2026-12-26，本地 + 实机同步）**——移除 `lost-hold` 惯性续发旧速度分支，目标丢失或未收到新帧时立即输出零速停车；新增 `last_scan_time` / `scan_timeout=0.5 s` 与 `_is_scan_blocking()`，`/scan` 缺失、超时、前向无有效点或近距有障碍时均禁止前进；已补充离线 `pytest` 单测回归。

#### `P0-04`：`scripts/pixar_arm_tracker_node.py` 的 `build_servo_msg()` 未在底层拦截 ID 6 与分 ID 硬限位
- **位置**：`scripts/pixar_arm_tracker_node.py`（`build_servo_msg()` 函数）
- **风险**：虽然当前调用路径（`move_to_neutral()` / `update_tracking()`）本身传参安全，但底层 `build_servo_msg()` 仅做通用 `[0, 1000]` 钳制。若后续通过 `roslaunch` 误传 `pan_id:=6` 或 `pan_min:=0`，函数不会拒绝发令。
- **修复状态**：**✅ 已修复（2026-12-26，本地 + 实机同步）**——新增 `SERVO_HARD_LIMITS`（`1:[220,780], 2:[600,820], 3:[0,250], 4:[220,590], 5:[300,700], 10:[200,700]`）与 `BLOCKED_SERVO_IDS = frozenset((6,))`，在 `build_servo_msg()` 底层强制丢弃 ID 6 及未授权 ID 并按分 ID 硬限位钳制；`send_servo_positions()` 拦截后若列表为空则不发布；`__init__()` 同步校验 `pan_id/tilt_id` 与参数上下界；已补充离线 `pytest` 单测回归。

---

### P1（重要 / 中危）

#### `P1-01`：`web/fpv_cockpit.html` v1 断连未清零操控状态，重连可能“自动继续走”
- **位置**：`web/fpv_cockpit.html`（v1 `ws.onclose`）
- **风险**：若操作员按住 `W` 或拖着摇杆时网络闪断，v1 仅将 `wsConnected` 设为 `false`，未清空 `keys`/`joyX`/`joyY`/`btnRot` 及机械臂定时序列。3 秒后自动重连成功，10 Hz 定时器会瞬间继续发出非零速度。
- **状态**：**已在 FPV 驾驶舱 v2.0 修复**——`ws.onclose`、`ws.onerror`、`blur`、`visibilitychange (hidden)`、`pagehide`、`beforeunload` 全部强制触发 `triggerSafetyStop()`：清零全部输入状态、取消动作序列、尝试三连发零速并弹出醒目红色“急停保护已触发”横幅（需手动点击“解除”后才恢复发送非零速度）。

#### `P1-02`：启动脚本错误分支先 `read` 等待按键再清理进程
- **位置**：`scripts/run_omni_navigation.sh`、`scripts/run_yolo_tracker.sh`、`scripts/run_pixar_arm.sh`
- **风险**：当 `move_base`、`yolo_depth_tracker` 或 `pixar_arm_tracker` 未在等待窗口内就绪时，脚本打印报错后直接停在 `read -r -n1 -s _key` 等待用户按键，`cleanup()` 不会立刻执行，后台 `roslaunch` 子进程会继续占住内存/摄像头。
- **修复建议**：在 `read` 之前显式调用 `cleanup` 释放后台进程与 GPU 显存。

#### `P1-03`：缺少 Jetson 4 GB 内存预检与 TensorRT 互斥保护
- **位置**：`scripts/run_yolo_tracker.sh`、`scripts/run_pixar_arm.sh`、`scripts/yolo_depth_tracker_node.py`
- **风险**：`run_yolo_tracker.sh` 与 `run_pixar_arm.sh` 均加载 `yolov5n.engine` + `pycuda`（统一内存下开销数百 MB），且 `yolo_depth_tracker_node.py` 申请两路 `2**24` 字节缓冲 + 每帧 `.copy()`。若两个 TensorRT 图标同时打开，在 `3.9 GiB` 总内存下极易触发 OOM Killer 误杀 `rosmaster` 或桌面会话。
- **修复建议**：启动前检查 `/proc/meminfo` 中 `MemAvailable >= 700 MB` 并互斥检测对方节点；发布 `debug_image` 可考虑节流或按订阅者数量（`get_num_connections() > 0`）跳过无订阅时的拷贝渲染。

#### `P1-04`：`scripts/run_omni_navigation.sh` 在 `killall -9 rosmaster` 前未先发零速刹车
- **位置**：`scripts/run_omni_navigation.sh`
- **风险**：直接停止 `start_app_node` 并强杀 `rosmaster`，若小车此刻恰好持有残留速度指令，存在短暂失控滑行风险。
- **修复建议**：先调用 `send_zero_brake`，再停止自启动服务并重启导航栈。

#### `P1-05`：`scripts/run_fpv_cockpit.sh` 默认端口回退到 `8888`（与 `jupyter-lab` 冲突）
- **位置**：`scripts/run_fpv_cockpit.sh` 第 8 行（`PREF_PORT="${FPV_PORT:-8888}"`）
- **风险**：仅通过 `autostart_fpv_cockpit.sh` 传入 `FPV_PORT=8889` 时才避开 `8888`；手动双击桌面 7 号图标或直接执行脚本时可能撞上 `jupyter-lab` 或因 `TIME_WAIT` 飘移到 `8890`。且 Python 3.6 的 `http.server` 为单线程，连接挂起可能阻塞其他终端加载。
- **修复建议**：将脚本默认值直接改为 `8889`，并在 `socket` 检测中启用 `SO_REUSEADDR`；后续可替换为 `socketserver.ThreadingMixIn` 轻量服务。

#### `P1-06`：`scripts/straight_test.py` 在 Python 3 下写入 CSV 崩溃
- **位置**：`scripts/straight_test.py`（`open(log_path, "wb")`）
- **风险**：虽指定了 `#!/usr/bin/python2`，但若被 `python3` 调用则 `csv.writer` 会抛 `TypeError: a bytes-like object is required, not 'str'`。
- **修复建议**：按 `sys.version_info[0] >= 3` 分支使用 `open(log_path, "w", newline="")`。

#### `P1-07`：`scripts/yolo_depth_tracker_node.py` / `run_yolo_tracker.sh` 缺少 `PYTHONPATH` 保护
- **位置**：`scripts/yolo_depth_tracker_node.py`、`scripts/run_yolo_tracker.sh`
- **风险**：`custom_ws/devel/setup.bash` 可能覆盖 `ros_ws` 的 Python 消息包搜索路径。`pixar_arm_tracker_node.py` 与 `run_pixar_arm.sh` 已做防御，而模块 5 未同步添加，特定 shell 环境下可能导入不到自定义消息。
- **修复建议**：复用模块 6 的 `sys.path` 保护写法，补充 `ros_ws/devel/lib/python2.7/dist-packages` 与 `/opt/ros/melodic/lib/python2.7/dist-packages`。

---

### P2（改进 / 低危）

| 编号 | 文件 | 发现与建议 |
| :--- | :--- | :--- |
| **`P2-01`** | `CMakeLists.txt` | 仅安装 `heading_hold_node.py` 及 `launch config`，遗漏其余脚本、`web/` 和 `desktop/` 安装规则。建议按需补全。 |
| **`P2-02`** | `package.xml` | 实机原文件 maintainer 为占位邮箱，且缺少 `nav_msgs`、`std_msgs`（及运行期 `ros_robot_controller`）依赖声明。公开仓库中已替换为项目 noreply 标识。 |
| **`P2-03`** | `config/mecanum_costmap_params.yaml`、`config/mecanum_teb_params.yaml` | `inflation_radius: 0.18 m` 与 `min_obstacle_dist: 0.15 m` 偏紧凑，高速全向横移时贴墙余量薄，建议现场确认 `footprint` 外扩后复核。 |
| **`P2-04`** | `scripts/autostart_dpms_120s.sh` | 固定 `sleep 8` 等待 X11，无 `xdpyinfo` 就绪检测；无运动安全影响。 |
| **`P2-05`** | `scripts/show_battery.py` | 纯只读实现规范、带 5 s 过期提示；但硬编码 Melodic Py2 路径且使用 `time.time()` 而非单调时钟。 |
| **`P2-06`** | `scripts/run_pixar_arm.sh` | 结尾打印静态有线 IP 提示，建议改为动态读取 `eth0`/`wlan0`（对齐 `run_fpv_cockpit.sh`）。 |

---

## 四、Python 2.7 / Python 3.6 双版本兼容性矩阵

| 脚本文件 | Shebang | Python 2.7.17 | Python 3.6.9+ | 备注 |
| :--- | :--- | :---: | :---: | :--- |
| `scripts/hardware_self_check.py` | `#!/usr/bin/env python` | ✅ 兼容 | ✅ 兼容 | 纯只读，零 `Publisher`，离线单测覆盖 |
| `scripts/show_battery.py` | `#!/usr/bin/env python2` | ✅ 兼容 | ⚠️ 语法兼容 | 硬编码 Melodic Py2 `dist-packages` |
| `scripts/heading_hold_node.py` | `#!/usr/bin/python2` | ✅ 兼容 | ✅ 语法兼容 | 纯标准库 + ROS 消息 |
| `scripts/straight_test.py` | `#!/usr/bin/python2` | ✅ 兼容 | ❌ 运行报错 | `open(..., "wb")` + `csv.writer` |
| `scripts/yolo_depth_tracker_node.py` | `#!/usr/bin/env python3` | ❌ 不兼容 | ✅ 兼容 | `import queue`、`math.isfinite`、TensorRT Py3 |
| `scripts/pixar_arm_tracker_node.py` | `#!/usr/bin/env python3` | ❌ 不兼容 | ✅ 兼容 | `import queue`、TensorRT Py3 |

---

## 五、总线舵机硬限位与协议核查表

- **协议核查**：全部自定义控制模块（模块 6、驾驶舱 v1/v2）均通过 **`/ros_robot_controller/bus_servo/set_state`** 发布浮点秒级 `duration`；**零处**调用会截断整数的 `/servo_controllers/port_id_1/multi_id_pos_dur`。
- **ID 6 隔离核查**：全仓静态搜索与 AST/JS 校验确认**零处**向 ID 6 下发指令。

| 舵机 ID | 关节功能 | 硬限位脉宽 | 安全参考位 | 模块 6 限制 | 驾驶舱 v1 | 驾驶舱 v2.0 |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: |
| **1** | 底座偏航 (Pan) | `[220, 780]` | home `500` | `[220, 780]` ✅ | `[220, 780]` ✅ | `[220, 780]` ✅ |
| **2** | 肩部 (Shoulder) | `[600, 820]` | home `765` | `[600, 820]` ✅ | `[600, 820]` ✅ | `[600, 820]` ✅ |
| **3** | 肘部 (Elbow) | `[0, 250]` | home `15` | `[0, 250]` ✅ | `[0, 250]` ✅ | `[0, 250]` ✅ |
| **4** | 腕部俯仰 (Tilt) | `[220, 590]` | init `150` / look-up `440` | `[220, 590]` ✅ | `[150, 590]` ⚠️ | **`[220, 590]` ✅** |
| **5** | 腕部旋转 (Roll) | `[300, 700]` | home `500` | `[300, 700]` ✅ | `[300, 700]` ✅ | `[300, 700]` ✅ |
| **6** | **未映射禁用** | **严禁发令** | — | **底层黑名单拦截 ✅** | 过滤未发 | **显式黑名单拦截 ✅** |
| **10** | 夹爪 (Gripper) | `[200, 700]` | open `260` / close `660` | `[200, 700]` ✅ | `[200, 700]` ✅ | `[200, 700]` ✅ |

---

## 六、修复优先级路线图

1. **已完成（含 2026-12-26 P0 全清零）**：
   - 修复全部 **4 项 P0**（`P0-01`–`P0-04`）：驾驶舱 v2.0 限位与断连保护；`heading_hold_node.py` `/scan` 超时/空帧 Fail-Safe 与看门狗 3 帧零速；`yolo_depth_tracker_node.py` 丢目标即停与 `/scan` 断流拦停；`pixar_arm_tracker_node.py` `build_servo_msg()` 底层 ID 6 硬拦截与分 ID 钳制。
   - 新增纯只读 `scripts/hardware_self_check.py` 与 `desktop/Hardware_SelfCheck.desktop`，实机验证 `PASS=7, WARN=0, FAIL=0`。
   - 建立脱离 ROS/Jetson 的 `tests/` 离线 `pytest` 单元测试与 GitHub Actions CI。
2. **下一阶段实机建议（P1 / P2 持续加固）**：
   - 优化 `P1-02`–`P1-07`（启动失败立即清理、`MemAvailable` 预检、`run_fpv_cockpit.sh` 默认 `8889`、`straight_test.py` Py3 CSV 兼容、模块 5 `PYTHONPATH` 保护）。
   - 可选新增高优先级 `/estop` (`std_msgs/Bool`) 订阅通道。
