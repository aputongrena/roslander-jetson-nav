#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""FPV 网页驾驶舱 2.1 轻量多线程 HTTP 后端（含安全模式控制 API）。

仅使用 Python 3 标准库，兼容 Jetson Nano Python 3.6.9 与现代 Python 3.x。
提供：
  - 静态托管 web/ 目录（防路径穿越、禁用目录列表）
  - GET  /api/mode/status  只读查询 5号/6号/depth_colormap 状态与 MemAvailable
  - POST /api/mode/start   白名单启动（强制互斥、内存 >= 600 MB 检查）
  - POST /api/mode/stop    停止前连续发 3 帧零速刹车，再优雅终止子进程组
  - GET  /api/power/status 只读查询 nvpmodel 档位与 voice_control 运行状态
  - POST /api/power/mode   白名单切换电源模式（eco: 5W+停语音空转 / perf: 10W MAXN）

安全原则：
  - 绝不使用 shell=True，绝不把用户输入拼接到任何命令中；
  - 本服务自身启动时不自动拉起任何 AI 模式或发送电机/舵机指令。
"""
import argparse
import json
import mimetypes
import os
import re
import signal
import socketserver
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from urllib.parse import unquote, urlparse

DEFAULT_HOST = "0.0.0.0"
DEFAULT_PORT = 8889
DEFAULT_WEB_DIR = "/home/ubuntu/custom_ws/src/roslander_upgrade/web"
MEM_MIN_MB = 600.0
ZERO_BRAKE_FRAMES = 3
MAX_BODY_BYTES = 4096
RGB_FALLBACK_TOPIC = "/gemini_camera/rgb/image_raw"
MUTEX_GROUP_TRT = "trt_ai"

# 固定常量脚本：零外部输入拼接，均通过白名单字典查表获取
_ROS_ENV_PREFIX = (
    "source /opt/ros/melodic/setup.bash >/dev/null 2>&1 && "
    "source /home/ubuntu/ros_ws/devel/setup.bash >/dev/null 2>&1 && "
    "source /home/ubuntu/custom_ws/devel/setup.bash >/dev/null 2>&1 && "
    "export ROS_MASTER_URI=\"${ROS_MASTER_URI:-http://localhost:11311}\" && "
)

_CUDA_ENV_PREFIX = (
    "export CUDA_HOME=/usr/local/cuda && "
    "export PATH=\"$CUDA_HOME/bin:$PATH\" && "
    "export LD_LIBRARY_PATH=\"$CUDA_HOME/lib64:${LD_LIBRARY_PATH:-}\" && "
    "export LD_PRELOAD=\"/usr/lib/aarch64-linux-gnu/libgomp.so.1:${LD_PRELOAD:-}\" && "
    "export PYTHONPATH=\"/home/ubuntu/ros_ws/devel/lib/python2.7/dist-packages:"
    "/home/ubuntu/custom_ws/devel/lib/python2.7/dist-packages:${PYTHONPATH:-}\" && "
)

MODE_SPECS = {
    "depth_colormap": {
        "label": "深度热力图",
        "topic": "/roslander_upgrade/depth_colormap",
        "mutex_group": None,
        "min_mem_mb": MEM_MIN_MB,
        "stop_grace_sec": 1.5,
        "match_tokens": ("depth_colormap_node.py",),
        "log_name": "depth_colormap_fpv.log",
        "cmd": [
            "/bin/bash",
            "-c",
            _ROS_ENV_PREFIX
            + "exec /usr/bin/python2 /home/ubuntu/custom_ws/src/roslander_upgrade/scripts/depth_colormap_node.py",
        ],
    },
    "pixar_arm": {
        "label": "6号皮克斯台灯盯人",
        "topic": "/pixar_arm/debug_image",
        "mutex_group": MUTEX_GROUP_TRT,
        "min_mem_mb": MEM_MIN_MB,
        "stop_grace_sec": 4.5,
        "match_tokens": ("pixar_arm_tracker_node.py", "pixar_arm_tracker.launch"),
        "log_name": "pixar_arm_fpv.log",
        "cmd": [
            "/bin/bash",
            "-c",
            _ROS_ENV_PREFIX
            + _CUDA_ENV_PREFIX
            + "exec roslaunch roslander_upgrade pixar_arm_tracker.launch",
        ],
    },
    "yolo_tracker": {
        "label": "5号AI追人",
        "topic": "/yolo_tracker/debug_image",
        "mutex_group": MUTEX_GROUP_TRT,
        "min_mem_mb": MEM_MIN_MB,
        "stop_grace_sec": 2.5,
        "match_tokens": ("yolo_depth_tracker_node.py", "yolo_depth_tracker.launch"),
        "log_name": "yolo_tracker_fpv.log",
        "cmd": [
            "/bin/bash",
            "-c",
            _ROS_ENV_PREFIX
            + _CUDA_ENV_PREFIX
            + "exec roslaunch roslander_upgrade yolo_depth_tracker.launch",
        ],
    },
}

VALID_START_MODES = tuple(sorted(MODE_SPECS.keys()))
VALID_STOP_MODES = VALID_START_MODES + ("all",)

# 电源模式白名单常量：绝不接受用户输入拼接，仅查表调用固定参数列表
_NVPMODEL_BIN = "/usr/sbin/nvpmodel"
_SUDO_BIN = "/usr/bin/sudo"
_PKILL_BIN = "/usr/bin/pkill"
_NVPMODEL_QUERY_CMD = [_NVPMODEL_BIN, "-q"]
_PKILL_VOICE_CMD = [_PKILL_BIN, "-x", "voice_control"]
_POWER_CMD_TIMEOUT_SEC = 6.0

POWER_SPECS = {
    "eco": {
        "mode_id": 1,
        "label": "5W 省电",
        "nvp_cmd": [_SUDO_BIN, "-n", _NVPMODEL_BIN, "-m", "1"],
        "stop_voice": True,
    },
    "perf": {
        "mode_id": 0,
        "label": "10W 满血",
        "nvp_cmd": [_SUDO_BIN, "-n", _NVPMODEL_BIN, "-m", "0"],
        "stop_voice": False,
    },
}
VALID_POWER_MODES = ("eco", "perf")

# 固定常量零速刹车指令：向 /cmd_vel 连续发布 3 帧全零 geometry_msgs/Twist
_ZERO_BRAKE_PY2 = (
    "import time, rospy; "
    "from geometry_msgs.msg import Twist; "
    "rospy.init_node('fpv_zero_brake', anonymous=True, disable_signals=True); "
    "pub = rospy.Publisher('/cmd_vel', Twist, queue_size=3); "
    "time.sleep(0.15); "
    "z = Twist(); "
    "[ (pub.publish(z), time.sleep(0.05)) for _ in range(3) ]"
)

_ZERO_BRAKE_CMD = [
    "/bin/bash",
    "-c",
    _ROS_ENV_PREFIX + "exec /usr/bin/python2 -c \"" + _ZERO_BRAKE_PY2 + "\"",
]


def parse_mem_available_mb(meminfo_text):
    """从 /proc/meminfo 文本中提取 MemAvailable 并转换为 MB。"""
    if not meminfo_text:
        return None
    for line in meminfo_text.splitlines():
        if line.startswith("MemAvailable:"):
            parts = line.split()
            if len(parts) >= 2:
                try:
                    kb = float(parts[1])
                    return round(kb / 1024.0, 1)
                except ValueError:
                    return None
    return None


def read_mem_available_mb(meminfo_path="/proc/meminfo"):
    """读取本机 /proc/meminfo 可用内存（MB）。"""
    try:
        with open(meminfo_path, "r", encoding="utf-8", errors="ignore") as fh:
            return parse_mem_available_mb(fh.read())
    except OSError:
        return None


def scan_proc_for_modes(proc_root="/proc", self_pid=None):
    """扫描 /proc/*/cmdline，识别外部（如桌面图标）启动的白名单模式进程。"""
    found = {mode: [] for mode in VALID_START_MODES}
    if not os.path.isdir(proc_root):
        return found
    my_pid = os.getpid() if self_pid is None else self_pid
    for entry in os.listdir(proc_root):
        if not entry.isdigit():
            continue
        pid = int(entry)
        if pid == my_pid:
            continue
        cmdline_path = os.path.join(proc_root, entry, "cmdline")
        try:
            with open(cmdline_path, "rb") as fh:
                raw = fh.read(4096)
        except OSError:
            continue
        if not raw:
            continue
        args = [part.decode("utf-8", errors="ignore") for part in raw.split(b"\x00") if part]
        if not args:
            continue
        joined = " ".join(args)
        # 避免匹配 grep / 查看日志等非节点命令
        base0 = os.path.basename(args[0])
        if base0 in ("grep", "egrep", "pgrep", "cat", "less", "tail", "head", "vim", "nano"):
            continue
        for mode, spec in MODE_SPECS.items():
            for token in spec["match_tokens"]:
                if token in joined:
                    found[mode].append(pid)
                    break
    return found


def parse_nvpmodel_status(output_text):
    """解析 `nvpmodel -q` 输出，提取档位 ID、名称与归一化模式。

    注意：非 sudo 执行时 Jetson 可能会附加 NVPM ERROR（读取 emc_iso_cap 权限不足），
    但只要输出中包含 `NV Power Mode:` 行即可安全提取当前档位。
    """
    result = {
        "nvp_available": False,
        "mode_id": None,
        "mode_name": None,
        "power_mode": "unknown",
        "power_label": "未知",
    }
    if not output_text:
        return result

    lines = output_text.splitlines()
    for idx, line in enumerate(lines):
        match = re.search(r"NV\s+Power\s+Mode:\s*(.+)", line, re.IGNORECASE)
        if not match:
            continue
        mode_name = match.group(1).strip()
        mode_id = None
        for nxt in lines[idx + 1:]:
            stripped = nxt.strip()
            if stripped.isdigit():
                mode_id = int(stripped)
                break
        upper_name = mode_name.upper()
        if mode_id == 1 or "5W" in upper_name:
            power_mode = "eco"
            power_label = "5W 省电"
        elif mode_id == 0 or "MAXN" in upper_name or "10W" in upper_name:
            power_mode = "perf"
            power_label = "10W 满血"
        else:
            power_mode = "unknown"
            power_label = mode_name or "未知"
        result.update({
            "nvp_available": True,
            "mode_id": mode_id,
            "mode_name": mode_name,
            "power_mode": power_mode,
            "power_label": power_label,
        })
        return result
    return result


def scan_proc_for_voice_control(proc_root="/proc", self_pid=None):
    """精确按进程名（comm）扫描 /proc，匹配语义与 `pkill -x voice_control` 一致。"""
    pids = []
    if not os.path.isdir(proc_root):
        return pids
    my_pid = os.getpid() if self_pid is None else self_pid
    for entry in os.listdir(proc_root):
        if not entry.isdigit():
            continue
        pid = int(entry)
        if pid == my_pid:
            continue
        comm_path = os.path.join(proc_root, entry, "comm")
        try:
            with open(comm_path, "r", encoding="utf-8", errors="ignore") as fh:
                comm = fh.read(128).strip()
        except OSError:
            continue
        if comm == "voice_control":
            pids.append(pid)
    return pids


def _default_run_cmd(cmd, timeout_sec=_POWER_CMD_TIMEOUT_SEC):
    """以 shell=False 执行白名单只读/功耗命令，兼容 Python 3.6.9。"""
    proc = subprocess.run(
        list(cmd),
        shell=False,
        stdin=subprocess.DEVNULL,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        universal_newlines=True,
        timeout=timeout_sec,
    )
    return proc.returncode, proc.stdout or "", proc.stderr or ""


def _is_sudo_permission_error(rc, combined_output):
    """判断是否因未配置无密码 sudo 或权限不足导致切换失败。"""
    if rc == 0:
        return False
    low = (combined_output or "").lower()
    markers = (
        "password is required",
        "no tty present",
        "not allowed to execute",
        "not in the sudoers",
        "permission denied",
        "sudo:",
        "authentication is required",
    )
    return any(m in low for m in markers)


def send_zero_vel_triple(frames=ZERO_BRAKE_FRAMES, timeout_sec=3.0):
    """向 /cmd_vel 连续发送 3 帧零速刹车，带超时防卡死。"""
    try:
        proc = subprocess.Popen(
            _ZERO_BRAKE_CMD,
            shell=False,
            stdin=subprocess.DEVNULL,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            close_fds=True,
        )
        try:
            proc.wait(timeout=timeout_sec)
            return proc.returncode == 0
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()
            return False
    except OSError:
        return False


def _default_popen(cmd, log_path):
    """以独立进程组、shell=False 启动白名单命令。"""
    log_fh = open(log_path, "ab")
    try:
        proc = subprocess.Popen(
            list(cmd),
            shell=False,
            stdin=subprocess.DEVNULL,
            stdout=log_fh,
            stderr=subprocess.STDOUT,
            preexec_fn=os.setsid if hasattr(os, "setsid") else None,
            close_fds=True,
        )
    except Exception:
        log_fh.close()
        raise
    return proc, log_fh


def _default_kill_pg(pid, sig):
    """向目标进程组发送信号（回退到单进程信号）。"""
    if hasattr(os, "getpgid") and hasattr(os, "killpg"):
        try:
            pgid = os.getpgid(pid)
            os.killpg(pgid, sig)
            return
        except ProcessLookupError:
            return
        except OSError:
            pass
    try:
        os.kill(pid, sig)
    except OSError:
        pass


def _default_pid_alive(pid):
    try:
        os.kill(pid, 0)
        return True
    except OSError:
        return False


def _default_kill_pid(pid, sig):
    try:
        os.kill(pid, sig)
    except OSError:
        pass


def resolve_static_path(web_dir, raw_path):
    """严格防路径穿越：将请求路径解析为 web_dir 内的真实文件绝对路径。"""
    parsed = unquote(raw_path or "/")
    if "\x00" in parsed:
        return None
    if parsed == "/" or parsed == "":
        parsed = "/fpv_cockpit.html"
    rel = parsed.lstrip("/\\")
    # 拒绝包含盘符或反斜杠跳级
    if ":" in rel or rel.startswith(".."):
        return None
    base_real = os.path.realpath(web_dir)
    target_real = os.path.realpath(os.path.join(base_real, rel))
    if target_real == base_real:
        return None
    prefix = base_real if base_real.endswith(os.sep) else base_real + os.sep
    if not target_real.startswith(prefix):
        return None
    return target_real


class ModeManager(object):
    """线程安全的 AI 模式生命周期管理器（支持全量依赖注入以便离线单测）。"""

    def __init__(
        self,
        mem_reader=None,
        proc_scanner=None,
        popen_fn=None,
        brake_fn=None,
        killpg_fn=None,
        killpid_fn=None,
        pid_alive_fn=None,
        sleep_fn=None,
        log_dir=None,
    ):
        self._lock = threading.Lock()
        self._managed = {}  # mode -> {"proc": Popen, "log_fh": file|None}
        self._mem_reader = mem_reader or read_mem_available_mb
        self._proc_scanner = proc_scanner or scan_proc_for_modes
        self._popen_fn = popen_fn or _default_popen
        self._brake_fn = brake_fn or send_zero_vel_triple
        self._killpg_fn = killpg_fn or _default_kill_pg
        self._killpid_fn = killpid_fn or _default_kill_pid
        self._pid_alive_fn = pid_alive_fn or _default_pid_alive
        self._sleep_fn = sleep_fn or time.sleep
        self._log_dir = log_dir or os.path.expanduser("~")

    def _reap_exited_locked(self):
        dead = []
        for mode, entry in self._managed.items():
            proc = entry["proc"]
            if proc.poll() is not None:
                dead.append(mode)
        for mode in dead:
            entry = self._managed.pop(mode)
            fh = entry.get("log_fh")
            if fh is not None:
                try:
                    fh.close()
                except OSError:
                    pass

    def _snapshot_locked(self):
        self._reap_exited_locked()
        ext_map = self._proc_scanner() or {}
        mem_mb = self._mem_reader()
        modes_out = {}
        active_ai = None

        for mode in VALID_START_MODES:
            spec = MODE_SPECS[mode]
            managed_entry = self._managed.get(mode)
            ext_pids = list(ext_map.get(mode) or [])
            if managed_entry is not None:
                pid = managed_entry["proc"].pid
                running = True
                managed = True
            elif ext_pids:
                pid = ext_pids[0]
                running = True
                managed = False
            else:
                pid = None
                running = False
                managed = False

            if running and spec["mutex_group"] == MUTEX_GROUP_TRT:
                active_ai = mode

            modes_out[mode] = {
                "running": running,
                "managed": managed,
                "pid": pid,
                "topic": spec["topic"],
                "label": spec["label"],
                "mutex_group": spec["mutex_group"],
            }

        return {
            "ok": True,
            "mem_available_mb": mem_mb,
            "mem_min_mb": int(MEM_MIN_MB),
            "active_ai_mode": active_ai,
            "modes": modes_out,
            "timestamp": round(time.time(), 2),
        }

    def get_status(self):
        with self._lock:
            return self._snapshot_locked()

    def start_mode(self, mode):
        """校验白名单、强制互斥、内存阈值后启动指定模式。返回 (http_code, dict)。"""
        if not isinstance(mode, str) or mode not in MODE_SPECS:
            return 400, {
                "ok": False,
                "error": "非法模式参数：仅允许 depth_colormap / pixar_arm / yolo_tracker。",
            }

        with self._lock:
            snap = self._snapshot_locked()
            spec = MODE_SPECS[mode]

            if snap["modes"][mode]["running"]:
                return 200, {
                    "ok": True,
                    "already_running": True,
                    "mode": mode,
                    "topic": spec["topic"],
                    "message": "「%s」已在运行中。" % spec["label"],
                    "status": snap,
                }

            # 强制互斥：pixar_arm 与 yolo_tracker 严禁同时启动
            if spec["mutex_group"] == MUTEX_GROUP_TRT:
                for other_mode, other_spec in MODE_SPECS.items():
                    if other_mode == mode:
                        continue
                    if other_spec["mutex_group"] == MUTEX_GROUP_TRT and snap["modes"][other_mode]["running"]:
                        return 409, {
                            "ok": False,
                            "error": (
                                "互斥保护：「%s」正在运行，严禁与「%s」同时启动"
                                "（均为 TensorRT 大内存节点），请先停止当前模式。"
                                % (other_spec["label"], spec["label"])
                            ),
                            "status": snap,
                        }

            # 内存安全阈值检查：MemAvailable >= 600 MB
            mem_mb = snap["mem_available_mb"]
            min_mb = float(spec["min_mem_mb"])
            if mem_mb is None:
                return 503, {
                    "ok": False,
                    "error": "无法读取系统可用内存 MemAvailable，出于安全已拒绝启动。",
                    "status": snap,
                }
            if float(mem_mb) < min_mb:
                return 503, {
                    "ok": False,
                    "error": (
                        "可用内存不足：当前 %.0f MB，低于安全阈值 %.0f MB，"
                        "已拒绝启动「%s」以防内存耗尽死机。"
                        % (float(mem_mb), min_mb, spec["label"])
                    ),
                    "status": snap,
                }

            log_path = os.path.join(self._log_dir, spec["log_name"])
            try:
                proc, log_fh = self._popen_fn(spec["cmd"], log_path)
            except OSError as exc:
                return 500, {
                    "ok": False,
                    "error": "启动「%s」失败：%s" % (spec["label"], str(exc)),
                    "status": snap,
                }

            self._managed[mode] = {"proc": proc, "log_fh": log_fh}
            self._sleep_fn(0.25)
            rc = proc.poll()
            if rc is not None:
                self._reap_exited_locked()
                return 500, {
                    "ok": False,
                    "error": "「%s」启动后立即退出（退出码 %s），请查看日志 %s。" % (
                        spec["label"], rc, log_path
                    ),
                    "status": self._snapshot_locked(),
                }

            new_snap = self._snapshot_locked()
            return 200, {
                "ok": True,
                "mode": mode,
                "topic": spec["topic"],
                "pid": proc.pid,
                "message": "已启动「%s」。" % spec["label"],
                "status": new_snap,
            }

    def _terminate_managed_locked(self, mode):
        entry = self._managed.get(mode)
        if entry is None:
            return False
        proc = entry["proc"]
        grace = float(MODE_SPECS[mode]["stop_grace_sec"])
        pid = proc.pid

        if proc.poll() is None:
            self._killpg_fn(pid, signal.SIGINT)
            deadline = time.time() + grace
            while proc.poll() is None and time.time() < deadline:
                self._sleep_fn(0.1)

        if proc.poll() is None:
            self._killpg_fn(pid, signal.SIGTERM)
            deadline = time.time() + 1.0
            while proc.poll() is None and time.time() < deadline:
                self._sleep_fn(0.1)

        if proc.poll() is None and hasattr(signal, "SIGKILL"):
            self._killpg_fn(pid, signal.SIGKILL)
            self._sleep_fn(0.2)

        self._managed.pop(mode, None)
        fh = entry.get("log_fh")
        if fh is not None:
            try:
                fh.close()
            except OSError:
                pass
        return True

    def _terminate_external_locked(self, mode, pids):
        alive_pids = [p for p in pids if self._pid_alive_fn(p)]
        if not alive_pids:
            return False
        grace = float(MODE_SPECS[mode]["stop_grace_sec"])
        for pid in alive_pids:
            self._killpid_fn(pid, signal.SIGINT)
        deadline = time.time() + grace
        while time.time() < deadline:
            if not any(self._pid_alive_fn(p) for p in alive_pids):
                return True
            self._sleep_fn(0.1)
        for pid in alive_pids:
            if self._pid_alive_fn(pid):
                self._killpid_fn(pid, signal.SIGTERM)
        self._sleep_fn(0.3)
        return True

    def stop_mode(self, mode, include_external=True):
        """停止指定模式或全部模式；停止前强制先连发 3 帧零速刹车。"""
        if not isinstance(mode, str) or mode not in VALID_STOP_MODES:
            return 400, {
                "ok": False,
                "error": "非法模式参数：仅允许 depth_colormap / pixar_arm / yolo_tracker / all。",
            }

        with self._lock:
            self._reap_exited_locked()
            targets = list(VALID_START_MODES) if mode == "all" else [mode]
            ext_map = (self._proc_scanner() or {}) if include_external else {}

            need_brake = (mode == "all")
            if not need_brake:
                for t in targets:
                    if t in self._managed or (include_external and ext_map.get(t)):
                        need_brake = True
                        break

            brake_sent = False
            if need_brake:
                brake_sent = bool(self._brake_fn(ZERO_BRAKE_FRAMES))

            stopped = []
            for t in targets:
                did = False
                if self._terminate_managed_locked(t):
                    did = True
                if include_external:
                    ext_pids = list(ext_map.get(t) or [])
                    if self._terminate_external_locked(t, ext_pids):
                        did = True
                if did:
                    stopped.append(t)

            new_snap = self._snapshot_locked()
            if stopped:
                labels = "、".join(MODE_SPECS[m]["label"] for m in stopped)
                msg = "已发送 3 帧零速刹车并停止：%s。" % labels
            else:
                msg = "已发送 3 帧零速保护（目标模式当前未运行）。" if brake_sent else "目标模式当前未运行。"

            return 200, {
                "ok": True,
                "mode": mode,
                "stopped": stopped,
                "brake_frames": ZERO_BRAKE_FRAMES if need_brake else 0,
                "brake_ok": brake_sent,
                "fallback_topic": RGB_FALLBACK_TOPIC,
                "message": msg,
                "status": new_snap,
            }

    def shutdown(self):
        """服务端退出时仅优雅终止本服务托管的子进程组。"""
        self.stop_mode("all", include_external=False)


class PowerManager(object):
    """线程安全的 Jetson 功耗档位与 voice_control 清理管理器（白名单防注入）。"""

    def __init__(self, run_cmd_fn=None, voice_scanner=None):
        self._lock = threading.Lock()
        self._run_cmd_fn = run_cmd_fn or _default_run_cmd
        self._voice_scanner = voice_scanner or scan_proc_for_voice_control

    def _query_status_locked(self):
        voice_pids = list(self._voice_scanner() or [])
        status = {
            "ok": True,
            "nvp_available": False,
            "mode_id": None,
            "mode_name": None,
            "power_mode": "unknown",
            "power_label": "未知",
            "voice_control_running": len(voice_pids) > 0,
            "voice_control_pids": voice_pids,
            "query_error": None,
            "timestamp": round(time.time(), 2),
        }
        try:
            rc, out, err = self._run_cmd_fn(list(_NVPMODEL_QUERY_CMD), _POWER_CMD_TIMEOUT_SEC)
        except FileNotFoundError:
            status["query_error"] = "未检测到 nvpmodel 工具（仅 Jetson 设备支持）"
            return status
        except subprocess.TimeoutExpired:
            status["query_error"] = "读取 nvpmodel 状态超时"
            return status
        except OSError as exc:
            status["query_error"] = "读取 nvpmodel 失败：%s" % str(exc)
            return status

        parsed = parse_nvpmodel_status((out or "") + "\n" + (err or ""))
        status.update(parsed)
        if not parsed["nvp_available"]:
            if rc != 0:
                status["query_error"] = "nvpmodel 查询失败（返回码 %s）" % rc
            else:
                status["query_error"] = "未能从 nvpmodel 输出解析当前功耗档位"
        return status

    def get_status(self):
        """只读查询当前 nvpmodel 档位与 voice_control 是否在运行。"""
        with self._lock:
            return self._query_status_locked()

    def _stop_voice_control_locked(self):
        """精确结束 voice_control 进程（绝不使用 pkill -f，不动底盘主控）。"""
        try:
            rc, out, err = self._run_cmd_fn(list(_PKILL_VOICE_CMD), _POWER_CMD_TIMEOUT_SEC)
        except FileNotFoundError:
            return False, "未找到 pkill 命令，未能清理 voice_control。"
        except subprocess.TimeoutExpired:
            return False, "清理 voice_control 超时。"
        except OSError as exc:
            return False, "清理 voice_control 失败：%s" % str(exc)

        if rc == 0:
            return True, "已结束空转的 voice_control 进程。"
        if rc == 1:
            return False, "voice_control 当前未运行，无需清理。"
        detail = ((err or "") + " " + (out or "")).strip()
        if _is_sudo_permission_error(rc, detail):
            return False, "权限不足，未能结束 voice_control（可手动执行 pkill -x voice_control）。"
        return False, "清理 voice_control 返回异常码 %s。" % rc

    def set_mode(self, mode):
        """仅允许 eco / perf 两种模式切换，无密码 sudo 缺失时返回友好降级提示。"""
        if not isinstance(mode, str) or mode not in POWER_SPECS:
            return 400, {
                "ok": False,
                "error": "非法电源模式参数：仅允许 eco / perf。",
            }

        spec = POWER_SPECS[mode]
        manual_cmd = "sudo nvpmodel -m %d" % spec["mode_id"]

        with self._lock:
            nvp_ok = False
            http_code = 200
            err_msg = None
            sudo_required = False

            try:
                rc, out, err = self._run_cmd_fn(list(spec["nvp_cmd"]), _POWER_CMD_TIMEOUT_SEC)
                combined = ((err or "") + "\n" + (out or "")).strip()
                if rc == 0:
                    nvp_ok = True
                elif _is_sudo_permission_error(rc, combined):
                    http_code = 403
                    sudo_required = True
                    err_msg = (
                        "未配置无密码 sudo 权限，无法自动切换至「%s」。"
                        "请通过 SSH 手动执行：%s"
                    ) % (spec["label"], manual_cmd)
                else:
                    http_code = 500
                    brief = combined.splitlines()[0][:120] if combined else ("返回码 %s" % rc)
                    err_msg = "切换「%s」失败：%s" % (spec["label"], brief)
            except FileNotFoundError:
                http_code = 503
                err_msg = "未检测到 sudo 或 nvpmodel 工具（仅 Jetson 设备支持自动切换）。"
            except subprocess.TimeoutExpired:
                http_code = 504
                err_msg = "切换「%s」超时，请稍后重试。" % spec["label"]
            except OSError as exc:
                http_code = 500
                err_msg = "切换「%s」异常：%s" % (spec["label"], str(exc))

            voice_stopped = False
            voice_note = None
            if spec["stop_voice"]:
                voice_stopped, voice_note = self._stop_voice_control_locked()

            latest = self._query_status_locked()
            if nvp_ok:
                msg = "已切换至「%s」（nvpmodel -m %d）。" % (spec["label"], spec["mode_id"])
                if voice_note:
                    msg = msg + " " + voice_note
                return 200, {
                    "ok": True,
                    "mode": mode,
                    "mode_id": spec["mode_id"],
                    "power_label": spec["label"],
                    "voice_stopped": voice_stopped,
                    "voice_note": voice_note,
                    "sudo_required": False,
                    "message": msg,
                    "status": latest,
                }

            if voice_note:
                err_msg = err_msg + "（" + voice_note + "）"
            return http_code, {
                "ok": False,
                "mode": mode,
                "mode_id": spec["mode_id"],
                "power_label": spec["label"],
                "voice_stopped": voice_stopped,
                "voice_note": voice_note,
                "sudo_required": sudo_required,
                "manual_cmd": manual_cmd if sudo_required else None,
                "error": err_msg,
                "status": latest,
            }


class ThreadingHTTPServer(socketserver.ThreadingMixIn, HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def make_handler(web_dir, manager, power_manager=None):
    """构造绑定静态目录、ModeManager 与 PowerManager 的 HTTP 请求处理器类。"""
    pwr = power_manager if power_manager is not None else PowerManager()

    class CockpitHandler(BaseHTTPRequestHandler):
        server_version = "ROSLanderFPV/2.1"

        def log_message(self, fmt, *args):
            # 仅记录 API 操作与异常，避免轮询刷爆日志
            path = getattr(self, "path", "")
            if path.startswith("/api/mode/status") or path.startswith("/api/power/status"):
                return
            sys.stderr.write("[FPV 2.1] %s - %s\n" % (self.address_string(), fmt % args))

        def _send_json(self, code, payload):
            raw = json.dumps(payload, ensure_ascii=False).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(raw)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.end_headers()
            if self.command != "HEAD":
                self.wfile.write(raw)

        def _read_json_body(self):
            try:
                length = int(self.headers.get("Content-Length", "0"))
            except ValueError:
                return None, "请求长度头无效"
            if length <= 0 or length > MAX_BODY_BYTES:
                return None, "请求体为空或超过大小限制"
            raw = self.rfile.read(length)
            try:
                data = json.loads(raw.decode("utf-8"))
            except (UnicodeDecodeError, ValueError):
                return None, "JSON 格式无效"
            if not isinstance(data, dict):
                return None, "请求体必须是 JSON 对象"
            return data, None

        def do_GET(self):
            self._handle_get_or_head(head_only=False)

        def do_HEAD(self):
            self._handle_get_or_head(head_only=True)

        def _handle_get_or_head(self, head_only):
            parsed = urlparse(self.path)
            path = parsed.path

            if path == "/api/mode/status":
                self._send_json(200, manager.get_status())
                return
            if path == "/api/power/status":
                self._send_json(200, pwr.get_status())
                return
            if path.startswith("/api/"):
                self._send_json(404, {"ok": False, "error": "未知 API 接口"})
                return

            target = resolve_static_path(web_dir, path)
            if target is None or not os.path.isfile(target):
                self._send_json(404, {"ok": False, "error": "文件不存在或路径被拒绝"})
                return

            ctype, _ = mimetypes.guess_type(target)
            if not ctype:
                ctype = "application/octet-stream"
            if ctype.startswith("text/") or ctype in ("application/javascript", "application/json"):
                ctype = ctype + "; charset=utf-8"

            try:
                with open(target, "rb") as fh:
                    content = fh.read()
            except OSError:
                self._send_json(404, {"ok": False, "error": "无法读取文件"})
                return

            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(content)))
            self.send_header("X-Content-Type-Options", "nosniff")
            if target.endswith(".html"):
                self.send_header("Cache-Control", "no-cache")
            self.end_headers()
            if not head_only:
                self.wfile.write(content)

        def do_POST(self):
            parsed = urlparse(self.path)
            path = parsed.path
            if path not in ("/api/mode/start", "/api/mode/stop", "/api/power/mode"):
                self._send_json(404, {"ok": False, "error": "未知 API 接口"})
                return

            data, err = self._read_json_body()
            if err is not None:
                self._send_json(400, {"ok": False, "error": err})
                return

            mode = data.get("mode")
            if path == "/api/mode/start":
                code, resp = manager.start_mode(mode)
            elif path == "/api/mode/stop":
                code, resp = manager.stop_mode(mode)
            else:
                code, resp = pwr.set_mode(mode)
            self._send_json(code, resp)

    return CockpitHandler


def main(argv=None):
    parser = argparse.ArgumentParser(description="ROSLander FPV 驾驶舱 2.1 后端服务")
    parser.add_argument("--host", default=DEFAULT_HOST, help="监听地址（默认 0.0.0.0）")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT, help="监听端口（默认 8889）")
    parser.add_argument("--web-dir", default=DEFAULT_WEB_DIR, help="静态页面根目录")
    args = parser.parse_args(argv)

    web_dir = os.path.realpath(args.web_dir)
    if not os.path.isdir(web_dir):
        sys.stderr.write("错误: 静态目录不存在: %s\n" % web_dir)
        return 1

    manager = ModeManager()
    power_manager = PowerManager()
    handler_cls = make_handler(web_dir, manager, power_manager)
    server = ThreadingHTTPServer((args.host, int(args.port)), handler_cls)

    stop_event = {"done": False}

    def _on_signal(signum, _frame):
        if stop_event["done"]:
            return
        stop_event["done"] = True
        sys.stderr.write("[FPV 2.1] 收到信号 %s，正在优雅退出...\n" % signum)
        threading.Thread(target=server.shutdown).start()

    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)

    sys.stderr.write(
        "[FPV 2.1] 驾驶舱服务已启动: http://%s:%d/fpv_cockpit.html (web_dir=%s)\n"
        % (args.host, args.port, web_dir)
    )
    sys.stderr.flush()

    try:
        server.serve_forever()
    finally:
        manager.shutdown()
        server.server_close()
        sys.stderr.write("[FPV 2.1] 驾驶舱服务已干净退出。\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
