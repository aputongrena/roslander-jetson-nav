<div align="center">

# ROSLander Jetson Nav

**Production-Safe Real-Robot Upgrade Suite for Hiwonder ROSLander (Jetson Nano · Ubuntu 18.04 · ROS Melodic)**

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

An **isolated, zero-factory-modification** real-robot upgrade package (`roslander_upgrade`) deployed under `/home/ubuntu/custom_ws/src/roslander_upgrade` on the Hiwonder ROSLander mecanum robot. The factory `~/ros_ws/src` tree stays **100% untouched**.

This repository bundles **8 functional desktop modules + 1 new read-only hardware self-check + 1 lightweight depth colormap node**, a **zero-CDN offline FPV web cockpit v2.1 (Cyber Edition)** served on port `8889` via a safe multithreaded mode-control API (`fpv_cockpit_server.py`), a line-level **safety audit** ([`docs/SAFETY_AUDIT.md`](docs/SAFETY_AUDIT.md)), **measured 2 m straight-line closed-loop benchmarks**, and an **offline `pytest` suite (49 tests) + GitHub Actions CI**.

> **Live Web Demos:** Browse the [portfolio page](https://aputongrena.github.io/) and try the companion [6-Algorithm Path Planning Lab](https://aputongrena.github.io/demos/nav-lab/) directly in your browser (the FPV cockpit itself runs offline on the physical Jetson Nano at port `:8889`).

---

## Core Capabilities

| # | Module | Key Files | Highlights |
| :---: | :--- | :--- | :--- |
| **0** | Battery Quick Check | `scripts/show_battery.py` | Read-only 3S Li-ion voltage monitor (`10.5–12.6 V`), 2 s refresh, stale-data alert |
| **1** | Open-Loop Baseline Test | `scripts/straight_test.py` | Preflight checks, 3-2-1 countdown, CSV logger, 5-round zero-`Twist` emergency brake |
| **2** | IMU Heading-Hold Loop | `scripts/heading_hold_node.py` | Bounded PD yaw correction using IMU `angular_velocity.z`, `0.5 s` silence watchdog |
| **3** | Obstacle-Stop Smart Demo | `heading_hold.launch` | Adds `±π` front-sector LiDAR stop (`< 0.38 m`) with hysteresis resume (`> 0.48 m`) |
| **4** | Mecanum Omni Navigation | `launch/mecanum_navigation.launch` | Wraps factory `navigation.launch` with `drive_type:=omni` + tuned TEB / costmap |
| **5** | TensorRT YOLOv5n + Depth | `scripts/yolo_depth_tracker_node.py` | Reuses factory `YoLov5TRT`, 7×7 median depth ranging, `±π` scan block (`< 0.35 m`) |
| **6** | Pixar Arm 3D Tracker | `scripts/pixar_arm_tracker_node.py` | Smooth damped PD wrist-camera tracking; chassis locked at zero; float `duration` |
| **7** | **FPV Web Cockpit v2.1** | `web/fpv_cockpit.html`, `scripts/fpv_cockpit_server.py` | Pure offline (`8889`): safe remote AI start/stop API, `92 / 65` quality toggle, radar, compass, arm sliders |
| **8** | **Read-Only Self-Check** | `scripts/hardware_self_check.py` | Zero-publisher 4 s check: battery, `/scan`, `/imu`, RGB fps, RAM, disk, ports |
| **9** | **5 Hz Depth Colormap** | `scripts/depth_colormap_node.py` | Read-only 5 Hz pseudo-color depth (`0.3–3.5 m`, warm near / cool far); skips render with zero subscribers |

---

## Hardware & ROS System Architecture

```mermaid
flowchart LR
    subgraph HW["Hiwonder ROSLander (Jetson Nano 4 GB)"]
        MCU["ros_robot_controller\n(Mecanum + Bus Servos + IMU + Battery)"]
        LIDAR["RPLIDAR S2L\n(Inverted 180 deg: rpy=0 0 pi)"]
        CAM["Orbbec Gemini RGB-D\n(640x480 RGB + Depth)"]
    end

    subgraph FACTORY["Factory Bringup (~/ros_ws/src — Read-Only)"]
        BR["start_app_node.service\n(rosmaster :11311)"]
        WVS["web_video_server (:8080)\nMJPEG /stream & /snapshot"]
        RB["rosbridge_websocket (:9090)\nNative WebSocket JSON"]
        JUP["jupyter-lab (:8888)\nReserved Factory Port"]
    end

    subgraph UPGRADE["roslander_upgrade (~/custom_ws/src)"]
        HH["heading_hold_node.py\n(IMU PD + +-pi Obstacle Stop)"]
        YT["yolo_depth_tracker_node.py\n(TensorRT FP16 + Depth)"]
        PA["pixar_arm_tracker_node.py\n(SetBusServoState, Float Dur)"]
        SC["hardware_self_check.py\n(Read-Only Diagnostics)"]
        DC["depth_colormap_node.py\n(5 Hz Read-Only Pseudo-Color)"]
        HTTP["fpv_cockpit_server.py (:8889)\nSafe Mode API + Offline Host"]
    end

    subgraph UI["Operator Browser (Desktop / Phone)"]
        FP["FPV Cockpit v2.1 (Cyber Edition)\nMode API | Quality 92/65 | Radar | Compass | Arm"]
    end

    MCU --> BR
    LIDAR -->|"/scan (+-pi = FRONT)"| HH
    LIDAR -->|"/scan (+-pi = FRONT)"| YT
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
    PA -->|"bus_servo/set_state\n(ID 1/2/3/4/5/10 only)"| MCU
    BR <--> RB
    HTTP --> FP
    WVS -->|"MJPEG + /snapshot (ACAO:*)"| FP
    RB <-->|"WS :9090 (Twist, Servo, Scan, IMU, Bat)"| FP
```

### Hardware Safety Redlines

- **Zero factory edits:** all custom code lives inside `/home/ubuntu/custom_ws/src/roslander_upgrade`; `~/ros_ws/src` is strictly untouched.
- **Bus servo protocol & ID 6 block:** commands must publish `ros_robot_controller/SetBusServoState` to `/ros_robot_controller/bus_servo/set_state` with **float-second `duration`**. The legacy `/servo_controllers/port_id_1/multi_id_pos_dur` topic truncates duration via `int()` and is forbidden. Unmapped **servo ID 6** is strictly blocked.
- **Operational servo hard limits:**

| ID | Joint | Hard Limit (pulse) | Safe Reference |
| :---: | :--- | :---: | :--- |
| `1` | Base Yaw (Pan) | `[220, 780]` | home `500` |
| `2` | Shoulder | `[600, 820]` | home `765` |
| `3` | Elbow | `[0, 250]` | home `15` |
| `4` | Wrist Pitch (Tilt) | `[220, 590]` | look-up `440` *(factory `init.d6a` is `150`)* |
| `5` | Wrist Roll | `[300, 700]` | home `500` |
| `6` | **Unmapped** | **BLOCKED** | **Never send commands** |
| `10` | Gripper | `[200, 700]` | open `260` / close `660` |

---

## Real-Robot Benchmark: 2 m Straight-Line Open-Loop vs IMU Heading-Hold

Tested on the physical ROSLander chassis at `0.20 m/s × 10.0 s` (`~2.0 m` travel, `20 Hz` logging). All 6 raw CSV runs are included in [`data/straight_test/`](data/straight_test/) and can be re-plotted with [`scripts/plot_heading_comparison.py`](scripts/plot_heading_comparison.py).

![Straight-line heading: open-loop vs IMU heading-hold](assets/heading_hold_comparison.png)

*Annotated headline from the measured comparison figure: **open-loop end `+3.84°` vs heading-hold end `-0.03°`, steady-state max deviation `-81.8%`**.*

| Run | Mode | Samples | Final Yaw (°) | Max `\|Yaw\|` (°) | Steady `t ≥ 2 s` Max `\|Yaw\|` (°) | Steady `t ≥ 2 s` RMS (°) | Odom Distance (m) |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| `#1` | `open_loop` | 202 | `-1.57` | `1.68` | `1.68` | `0.87` | `1.990` |
| `#2` | `open_loop` | 202 | `-6.07` | `6.36` | `6.36` | `4.36` | `1.991` |
| `#3` | `open_loop` | 202 | `+6.91` | `6.91` | `6.91` | `1.46` | `1.983` |
| `#4` | `open_loop` | 202 | `+3.84` | `4.01` | `4.01` | `3.09` | `1.986` |
| **`#1`** | **`heading_hold`** | 202 | **`+0.58`** | `1.09` | **`0.68`** | **`0.28`** | `1.988` |
| **`#2`** | **`heading_hold`** | 202 | **`-0.03`** | `1.10` | **`0.49`** | **`0.22`** | `1.975` |

> **Transparency note:** Across all 6 CSV logs, the **mean** steady-state (`t ≥ 2.0 s`) peak deviation dropped from `4.74°` (4 open-loop runs, including `#3`'s late bump) to `0.59°` (2 heading-hold runs), an **87.6% mean reduction**, and steady-state RMS dropped from `2.45°` to `0.25°`. Raw `/imu` orientation quaternions on this unit are all-zero, so `straight_test.py` logs gyro-integrated relative yaw (`imu_corrected_gyro_integration_fallback`).

---

## Engineering Pitfalls & Postmortems

### 1. RPLIDAR S2L Inverted 180° (`±π rad` is FRONT, not `0 rad`)
- **Root cause:** Factory URDF (`roslander_description/urdf/roslander.urdf.xacro`, lines 135–139) defines `lidar_joint` with `rpy="0 0 3.14159265358979"`. A naive `|angle| <= half` check looks **backward** toward the chassis/screen (~`0.06 m`, filtered out by `> 0.12 m`), leaving front obstacle avoidance blind!
- **Fix:** Check `abs(normalize_angle(angle)) >= math.pi - half` with `range_min = 0.15 m`. In the FPV v2.1 polar radar canvas, map `bodyAngle = normAngle(sensorAngle + Math.PI)` so **`±π rad` points straight UP (`FRONT`)**.
- **Bonus catch:** An older local staging backup still carried the `0 rad` bug; pulling directly from the live robot confirmed `heading_hold_node.py` and `yolo_depth_tracker_node.py` are patched. Never overwrite the live robot from stale staging snapshots.

### 2. Bus Servo `duration` Integer Truncation (`0.08 s → 0 ms`)
- **Root cause:** The legacy wrapper `/servo_controllers/port_id_1/multi_id_pos_dur` casts `duration` with `int()`, turning smooth tracking pulses like `0.08 s` into `0 ms` full-speed snaps that stress gears and camera mounts.
- **Fix:** Publish `SetBusServoState` directly to `/ros_robot_controller/bus_servo/set_state` with float seconds (`0.02–5.0 s`), enforce per-ID hard limits, and block unmapped **ID 6**.

### 3. 4 GB Unified RAM, Dual-Python Melodic & Port `8889` Planning
- **Memory budget:** Jetson Nano has `3.9 GiB` unified RAM; after `start_app_node`, `jupyter-lab`, `rosbridge`, and `web_video_server`, only `~1.6 GiB` remains available. Never launch Module 5 (YOLOv5n tracking) and Module 6 (Pixar arm tracking) simultaneously—both load TensorRT `yolov5n.engine` + `pycuda`. `hardware_self_check.py` reads RGB **metadata only** (zero pixel copy) to stay lightweight.
- **Port allocation:** `8888` is occupied by factory `jupyter-lab`, `8080` by `web_video_server` (must pass literal `/` without `%2F` encoding!), and `9090` by `rosbridge_websocket`. The offline FPV cockpit is pinned to **`8889`** with zero external CDN dependencies.
- **Dual Python:** ROS Melodic runs `Python 2.7.17` for standard nodes (`show_battery.py`, `heading_hold_node.py`, `straight_test.py`) while TensorRT nodes require `Python 3.6.9`. `hardware_self_check.py` is compatible with both `2.7` and `3.6+`.

---

## FPV Web Cockpit v2.1 (Cyber Edition)

Served as a single offline file ([`web/fpv_cockpit.html`](web/fpv_cockpit.html)) via [`scripts/fpv_cockpit_server.py`](scripts/fpv_cockpit_server.py) — **zero external CDN, fonts, or internet access required**, responsive across desktop, tablet, and mobile portrait/landscape:

### What's New in v2.1
- **Safe Remote AI Mode Control API (`scripts/fpv_cockpit_server.py`):** Stdlib-only Python 3 multithreaded server exposing `GET /api/mode/status`, `POST /api/mode/start`, and `POST /api/mode/stop`.
  - **Injection-safe:** Strictly looks up commands from a fixed `MODE_SPECS` whitelist (`shell=False`, zero user input concatenation), blocks path traversal, disables directory listings, and caps request bodies at `4096 B`.
  - **TRT Mutual Exclusion & 600 MB Memory Guard:** Enforces `trt_ai` mutual exclusion between Module 5 (YOLOv5n tracking) and Module 6 (Pixar arm tracking) and rejects launches when `MemAvailable < 600 MB`.
  - **Zero-Speed Brake on Stop:** Publishes 3 consecutive zero `Twist` frames before gracefully terminating the target process group. Starts up with zero auto-launched AI modes or motor/servo commands.
- **5 Hz Depth Colormap Node (`scripts/depth_colormap_node.py`):** Dual Python `2.7 / 3.6+` read-only node converting `/gemini_camera/depth/image_raw` (`0.3–3.5 m`) into BGR pseudo-color (**near warm red/yellow → far cool blue/violet**, invalid `0`/NaN/Inf pixels strictly black). Rate-limited to `5 Hz`, skips rendering when there are zero subscribers, and holds zero chassis/servo publishers.
- **Stream Quality Toggle (`92 / 65`):** One-click MJPEG quality switch between **High (`92`, default)** and **Data-Saver (`65`)** directly in the cockpit video bar.

### Core Cockpit Features

- **2D Polar LiDAR Radar Canvas:** `±π rad` rotated UP (`FRONT`), `±15°` sector highlight, dashed **`0.35 m` danger** / **`0.60 m` warn** rings, switchable `1.5 / 2.5 / 4.0 m` range.
- **IMU Heading Compass Gauge:** Real-time `/imu` yaw dial supporting both valid quaternions (`QUAT`) and gyro-z integration fallback (`GYRO`) with one-click zero reference.
- **One-Click MJPEG Snapshot:** Downloads live frames via `web_video_server:8080/snapshot` (CORS-friendly) with offscreen-canvas fallback.
- **Hard-Limited Servo Fine-Tune Sliders:** Strictly IDs `1 / 2 / 3 / 4 / 5 / 10` (ID `6` explicitly blocklisted & visually locked), float-second duration slider, safe home (`ID4 = 440`) and stowed preset (`ID4 = 220`).
- **Disconnect / Background Safety Latch:** `ws.onclose`, `ws.onerror`, `blur`, and `visibilitychange (hidden)` automatically clear inputs, cancel arm sequences, triple-send zero `Twist`, and show a latched red alert banner until manually cleared.

---

## Deployment & Offline Testing

### 1. Run Offline Tests (No Jetson / ROS / GPU Required)

```bash
python -m pytest -v tests/
```

All **49 unit & static checks** run via AST extraction in `< 1.1 s` (covering `±π` sector filtering, PD heading hold & obstacle hysteresis, `/scan` staleness fail-safe, servo protocol & ID 6 isolation, Pixar arm 3-stage greet state machine, read-only AST verification of `hardware_self_check.py`, `fpv_cockpit_server.py` whitelist/mutex/600 MB guard API, `depth_colormap_node.py` normalization & rate-limiting, and zero-CDN/ES5 checks on `web/fpv_cockpit.html`). Verified automatically on every push/PR by [`.github/workflows/ci.yml`](.github/workflows/ci.yml).

### 2. Deploy to ROSLander (`roslander_upgrade`)

```bash
# On the robot — NEVER touch ~/ros_ws/src
mkdir -p ~/custom_ws/src
# Copy repository files into ~/custom_ws/src/roslander_upgrade
cd ~/custom_ws && catkin_make
source ~/custom_ws/devel/setup.bash

# Always back up the previous cockpit before updating
cp ~/custom_ws/src/roslander_upgrade/web/fpv_cockpit.html \
   ~/custom_ws/src/roslander_upgrade/web/fpv_cockpit.v1.bak.html

# Run read-only hardware self-check (sends zero motor/servo commands)
python2 ~/custom_ws/src/roslander_upgrade/scripts/hardware_self_check.py --duration 4

# Serve offline FPV cockpit v2.1 (with safe mode API) on port 8889
FPV_PORT=8889 bash ~/custom_ws/src/roslander_upgrade/scripts/run_fpv_cockpit.sh
# Access via http://<robot-ip>:8889/fpv_cockpit.html
```

### 3. Safety Audit

See [`docs/SAFETY_AUDIT.md`](docs/SAFETY_AUDIT.md) for the complete 8-module P0/P1/P2 audit, E-stop / watchdog review, Python 2.7/3.6 compatibility matrix, and recommended next-stage hardening roadmap.

---

## License

MIT License — see [`LICENSE`](LICENSE).
