#!/usr/bin/env bash
# Double-click launcher (icon 5): one-click start of the YOLOv5n + depth 3D
# tracker. The chassis stays at zero until a target is locked. On exit or
# Ctrl+C it forces zero velocity and cleans up the launch started here.

set +e

ROS_SETUP="/opt/ros/melodic/setup.bash"
ROS_WS_SETUP="/home/ubuntu/ros_ws/devel/setup.bash"
WS_SETUP="/home/ubuntu/custom_ws/devel/setup.bash"
TYPERC="/home/ubuntu/ros_ws/.typerc"
LOG_FILE="$HOME/yolo_tracker_launch.log"

# shellcheck disable=SC1090
source "$ROS_SETUP"
# shellcheck disable=SC1090
source "$ROS_WS_SETUP"
# shellcheck disable=SC1090
source "$WS_SETUP"
# shellcheck disable=SC1090
source "$TYPERC" >/dev/null 2>&1

# CUDA environment required by TensorRT/pycuda (same as factory .robotrc).
export CUDA_HOME=/usr/local/cuda
export PATH="$CUDA_HOME/bin:$PATH"
export LD_LIBRARY_PATH="$CUDA_HOME/lib64:$LD_LIBRARY_PATH"
export LD_PRELOAD="/usr/lib/aarch64-linux-gnu/libgomp.so.1:$LD_PRELOAD"

export ROS_MASTER_URI="${ROS_MASTER_URI:-http://localhost:11311}"
export DISPLAY="${DISPLAY:-:0.0}"

LAUNCH_PID=""
LAUNCH_PGID=""
CLEANED=0

send_zero() {
  /usr/bin/python2 /home/ubuntu/custom_ws/src/roslander_upgrade/scripts/straight_test.py \
    --stop-only --topic /cmd_vel >/dev/null 2>&1 || true
}

cleanup() {
  if [ "$CLEANED" -eq 1 ]; then
    return 0
  fi
  CLEANED=1
  echo ""
  echo "结束清理：发送零速并关闭本次启动的 yolo_depth_tracker ..."
  send_zero
  if [ -n "$LAUNCH_PID" ]; then
    rosnode kill /yolo_depth_tracker >/dev/null 2>&1 || true
    sleep 1
    if [ -n "$LAUNCH_PGID" ]; then
      kill -INT "-$LAUNCH_PGID" 2>/dev/null || true
      sleep 1
      kill -TERM "-$LAUNCH_PGID" 2>/dev/null || true
      sleep 1
      kill -KILL "-$LAUNCH_PGID" 2>/dev/null || true
    else
      kill -INT "$LAUNCH_PID" 2>/dev/null || true
      sleep 1
      pkill -P "$LAUNCH_PID" 2>/dev/null || true
      kill -TERM "$LAUNCH_PID" 2>/dev/null || true
      sleep 1
      kill -KILL "$LAUNCH_PID" 2>/dev/null || true
    fi
    echo "已关闭本次启动的 yolo_depth_tracker (PID=$LAUNCH_PID)."
  fi
  send_zero
  echo "清理完成。launch 日志: $LOG_FILE"
}

trap cleanup EXIT INT TERM

echo "=============================================="
echo " 5_AI视觉3D追踪 / YOLOv5n + 深度定距"
echo " 默认目标: person（可改 bottle/cup）"
echo " 横向 PD + 前后定距 + /scan 前方 <0.35 m 禁行"
echo " 请确认车辆周边安全；未锁定目标前不会运动"
echo "=============================================="

set -m
roslaunch roslander_upgrade yolo_depth_tracker.launch \
  >"$LOG_FILE" 2>&1 &
LAUNCH_PID=$!
LAUNCH_PGID="$(ps -o pgid= -p "$LAUNCH_PID" 2>/dev/null | tr -d '[:space:]')"
echo "launch_pid=$LAUNCH_PID launch_pgid=$LAUNCH_PGID"

READY=0
for _ in $(seq 1 120); do
  if rosnode list 2>/dev/null | grep -qx '/yolo_depth_tracker'; then
    READY=1
    break
  fi
  sleep 0.5
done
if [ "$READY" -ne 1 ]; then
  echo "错误: yolo_depth_tracker 未在等待窗口内就绪。请查看: $LOG_FILE"
  read -r -n1 -s _key
  exit 1
fi
echo "yolo_depth_tracker 已就绪（TensorRT 引擎加载完成）。"
echo "调试图像话题: /yolo_tracker/debug_image"
echo "按 Ctrl+C 结束并自动刹停。"

# Keep this window in the foreground so Ctrl+C reaches the trap.
wait "$LAUNCH_PID"

cleanup
trap - EXIT INT TERM
echo "追踪进程已结束。"
echo "按任意键关闭窗口..."
read -r -n1 -s _key
