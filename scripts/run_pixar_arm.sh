#!/usr/bin/env bash
# 桌面 6 号图标启动脚本：皮克斯台灯追人（机械臂 3D 盯人互动）。
# 底盘全程保持静止；退出或 Ctrl+C 时发零速保护并干净结束本次启动的节点。

set +e

ROS_SETUP="/opt/ros/melodic/setup.bash"
ROS_WS_SETUP="/home/ubuntu/ros_ws/devel/setup.bash"
WS_SETUP="/home/ubuntu/custom_ws/devel/setup.bash"
TYPERC="/home/ubuntu/ros_ws/.typerc"
LOG_FILE="$HOME/pixar_arm_launch.log"

# shellcheck disable=SC1090
source "$ROS_SETUP"
# shellcheck disable=SC1090
source "$ROS_WS_SETUP"
# shellcheck disable=SC1090
source "$WS_SETUP"
# shellcheck disable=SC1090
source "$TYPERC" >/dev/null 2>&1

# TensorRT / pycuda 必需的 CUDA 与 OpenMP 环境（与 run_yolo_tracker.sh 一致）
export CUDA_HOME=/usr/local/cuda
export PATH="$CUDA_HOME/bin:$PATH"
export LD_LIBRARY_PATH="$CUDA_HOME/lib64:$LD_LIBRARY_PATH"
export LD_PRELOAD="/usr/lib/aarch64-linux-gnu/libgomp.so.1:$LD_PRELOAD"
# 防止 custom_ws/devel/setup.bash 覆盖掉 ros_ws 的 Python 消息路径（ros_robot_controller 等）
export PYTHONPATH="/home/ubuntu/ros_ws/devel/lib/python2.7/dist-packages:/home/ubuntu/custom_ws/devel/lib/python2.7/dist-packages:${PYTHONPATH:-}"

export ROS_MASTER_URI="${ROS_MASTER_URI:-http://localhost:11311}"
export DISPLAY="${DISPLAY:-:0.0}"

TARGET_CLASS="${1:-person}"
LAUNCH_PID=""
LAUNCH_PGID=""
CLEANED=0

send_zero() {
  /usr/bin/python2 /home/ubuntu/custom_ws/src/roslander_upgrade/scripts/straight_test.py \
    --stop-only --topic /cmd_vel >/dev/null 2>&1 || true
  /usr/bin/python2 /home/ubuntu/custom_ws/src/roslander_upgrade/scripts/straight_test.py \
    --stop-only --topic /controller/cmd_vel >/dev/null 2>&1 || true
}

cleanup() {
  if [ "$CLEANED" -eq 1 ]; then
    return 0
  fi
  CLEANED=1
  echo ""
  echo "结束清理：发送底盘零速保护并优雅关闭 pixar_arm_tracker（自动回中）..."
  send_zero
  if [ -n "$LAUNCH_PID" ]; then
    if [ -n "$LAUNCH_PGID" ]; then
      kill -INT "-$LAUNCH_PGID" 2>/dev/null || true
    else
      kill -INT "$LAUNCH_PID" 2>/dev/null || true
    fi
    # 留出足够时间让节点执行平滑回到中立姿态
    sleep 2.5
    rosnode kill /pixar_arm_tracker >/dev/null 2>&1 || true
    sleep 0.8
    if [ -n "$LAUNCH_PGID" ]; then
      kill -TERM "-$LAUNCH_PGID" 2>/dev/null || true
      sleep 0.8
      kill -KILL "-$LAUNCH_PGID" 2>/dev/null || true
    else
      pkill -P "$LAUNCH_PID" 2>/dev/null || true
      kill -TERM "$LAUNCH_PID" 2>/dev/null || true
      sleep 0.8
      kill -KILL "$LAUNCH_PID" 2>/dev/null || true
    fi
    echo "已关闭 pixar_arm_tracker (PID=$LAUNCH_PID)。"
  fi
  send_zero
  echo "清理完成。日志: $LOG_FILE"
}

trap cleanup EXIT INT TERM

echo "=============================================="
echo " 6_皮克斯台灯追人 / 机械臂 3D 盯人互动"
echo " 目标类别: $TARGET_CLASS（可传入 bottle / cup）"
echo " 舵机通道: /ros_robot_controller/bus_servo/set_state"
echo " 安全范围: ID1[220~780]  ID4[220~590]"
echo " 底盘全程锁定零速；按 Ctrl+C 平滑回中并退出"
echo "=============================================="

send_zero

set -m
roslaunch roslander_upgrade pixar_arm_tracker.launch \
  target_class:="$TARGET_CLASS" \
  >"$LOG_FILE" 2>&1 &
LAUNCH_PID=$!
LAUNCH_PGID="$(ps -o pgid= -p "$LAUNCH_PID" 2>/dev/null | tr -d '[:space:]')"
echo "launch_pid=$LAUNCH_PID launch_pgid=$LAUNCH_PGID"

READY=0
for _ in $(seq 1 120); do
  if rosnode list 2>/dev/null | grep -qx '/pixar_arm_tracker'; then
    READY=1
    break
  fi
  sleep 0.5
done

if [ "$READY" -ne 1 ]; then
  echo "错误: pixar_arm_tracker 未在等待窗口内就绪，请查看日志: $LOG_FILE"
  tail -n 30 "$LOG_FILE" 2>/dev/null || true
  echo "按任意键关闭窗口..."
  read -r -n1 -s _key
  exit 1
fi

echo "pixar_arm_tracker 已就绪（TensorRT 引擎加载完成）。"
echo "调试画面话题: /pixar_arm/debug_image"
echo "网页预览地址: http://192.168.137.155:8080/stream?topic=/pixar_arm/debug_image"
echo "按 Ctrl+C 平滑回中并退出。"

wait "$LAUNCH_PID"

cleanup
trap - EXIT INT TERM
echo "皮克斯台灯追人进程已结束。"
echo "按任意键关闭窗口..."
read -r -n1 -s _key
