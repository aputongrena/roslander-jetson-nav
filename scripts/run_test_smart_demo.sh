#!/usr/bin/env bash
# Double-click launcher (icon 3): start the custom heading_hold node with the
# lidar obstacle-stop extension, then run the IMU-closed-loop straight test
# through /cmd_vel_raw. On exit or Ctrl+C it sends zero velocity and cleans up
# only the heading_hold launch started by this script.

set +e

ROS_SETUP="/opt/ros/melodic/setup.bash"
WS_SETUP="/home/ubuntu/custom_ws/devel/setup.bash"
SCRIPT_DIR="/home/ubuntu/custom_ws/src/roslander_upgrade/scripts"
TEST_SCRIPT="$SCRIPT_DIR/straight_test.py"
LOG_DIR="$HOME/straight_test_logs/launch_logs"
TIMESTAMP="$(date +%Y%m%d_%H%M%S)"
LAUNCH_LOG="$LOG_DIR/smart_demo_${TIMESTAMP}.log"

mkdir -p "$LOG_DIR"

echo "=============================================="
echo " 3_防撞抗扰动演示 / heading_hold + obstacle_stop"
echo " 指令: 0.22 m/s x 20.0 s（enable_obstacle_stop=true）"
echo " 障碍急停: 前方 <0.38 m 刹停，>0.48 m 自动恢复"
echo " 请确认车辆前方和周围安全，车轮附近无人"
echo "=============================================="

# ROS Melodic setup scripts are not safe under "set -u".
# shellcheck disable=SC1090
source "$ROS_SETUP"
# shellcheck disable=SC1090
source "$WS_SETUP"
export ROS_MASTER_URI="${ROS_MASTER_URI:-http://localhost:11311}"

STARTED_BY_US=0
LAUNCH_PID=""
LAUNCH_PGID=""
CLEANED=0

node_exists() {
  rosnode list 2>/dev/null | grep -qx '/heading_hold_node'
}

send_zero_brake() {
  # Zero-only safety call: five zero Twist rounds to /cmd_vel and fallbacks.
  /usr/bin/python2 "$TEST_SCRIPT" --stop-only --topic /cmd_vel >/dev/null 2>&1 || true
}

cleanup() {
  if [ "$CLEANED" -eq 1 ]; then
    return 0
  fi
  CLEANED=1

  echo ""
  echo "正在执行结束清理：先发送零速，再关闭本次启动的 heading_hold ..."
  send_zero_brake

  if [ "$STARTED_BY_US" -eq 1 ] && [ -n "$LAUNCH_PID" ]; then
    rosnode kill /heading_hold_node >/dev/null 2>&1 || true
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
    echo "已关闭本次启动的 heading_hold launch (PID=$LAUNCH_PID)."
  else
    echo "未由本脚本启动 heading_hold，因此不关闭外部已有节点。"
  fi

  send_zero_brake
  echo "清理完成。launch 日志: $LAUNCH_LOG"
}

trap cleanup EXIT INT TERM

if node_exists; then
  echo "检测到已有 /heading_hold_node 在运行；本次将复用，结束时不会关闭该外部节点。"
else
  echo "后台启动: roslaunch roslander_upgrade heading_hold.launch (obstacle stop enabled)"
  # Job control gives the background roslaunch its own process group, allowing
  # cleanup of the launch process and all node children started by it.
  set -m
  roslaunch roslander_upgrade heading_hold.launch \
    imu_topic:=/imu \
    kp:=1.8 kd:=0.18 max_wz_corr:=0.6 \
    enable_obstacle_stop:=true \
    stop_distance:=0.38 resume_distance:=0.48 \
    >"$LAUNCH_LOG" 2>&1 &
  LAUNCH_PID=$!
  LAUNCH_PGID="$(ps -o pgid= -p "$LAUNCH_PID" 2>/dev/null | tr -d '[:space:]')"
  STARTED_BY_US=1
  echo "launch_pid=$LAUNCH_PID launch_pgid=$LAUNCH_PGID"
  echo "launch_log=$LAUNCH_LOG"

  sleep 2
  READY=0
  for _ in $(seq 1 20); do
    if node_exists; then
      READY=1
      break
    fi
    sleep 0.25
  done

  if [ "$READY" -ne 1 ]; then
    echo "错误: heading_hold_node 在等待窗口内未就绪。"
    echo "请查看 launch 日志: $LAUNCH_LOG"
    cleanup
    echo "按任意键关闭窗口..."
    read -r -n1 -s _key
    exit 1
  fi
  echo "heading_hold_node 已就绪，/cmd_vel_raw 已由该节点订阅。"
fi

/usr/bin/python2 "$TEST_SCRIPT" \
  --topic /cmd_vel_raw \
  --speed 0.22 \
  --duration 20.0 \
  --countdown 3 \
  --tag smart_demo
TEST_RC=$?

cleanup
trap - EXIT INT TERM

echo ""
echo "测试进程已结束，返回码: $TEST_RC"
echo "CSV 日志目录: /home/ubuntu/straight_test_logs/"
echo "launch 日志: $LAUNCH_LOG"
echo "按任意键关闭窗口..."
read -r -n1 -s _key
exit "$TEST_RC"
