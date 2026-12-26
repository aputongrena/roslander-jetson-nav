#!/usr/bin/env bash
# Double-click launcher (icon 4): start the upgraded mecanum omni navigation
# (roslander_upgrade/mecanum_navigation.launch with drive_type:=omni + tuned
# TEB/costmap) plus the original navigation RViz view. On exit or Ctrl+C it
# sends zero velocity and cleans up the launch processes started here.

set +e

ROS_SETUP="/opt/ros/melodic/setup.bash"
ROS_WS_SETUP="/home/ubuntu/ros_ws/devel/setup.bash"
WS_SETUP="/home/ubuntu/custom_ws/devel/setup.bash"
TYPERC="/home/ubuntu/ros_ws/.typerc"
RVIZ_CFG="/home/ubuntu/ros_ws/src/navigation/rviz/navigation_desktop.rviz"
LOG_FILE="$HOME/omni_navigation_launch.log"

# shellcheck disable=SC1090
source "$ROS_SETUP"
# shellcheck disable=SC1090
source "$ROS_WS_SETUP"
# shellcheck disable=SC1090
source "$WS_SETUP"
# Machine env (MACHINE_TYPE / LIDAR_TYPE / DEPTH_CAMERA_TYPE / JETSON_ALT ...).
# shellcheck disable=SC1090
source "$TYPERC" >/dev/null 2>&1

export ROS_MASTER_URI="${ROS_MASTER_URI:-http://localhost:11311}"
export DISPLAY="${DISPLAY:-:0.0}"

NAV_PID=""
NAV_PGID=""
PP_PID=""
PP_PGID=""
CLEANED=0

send_zero_brake() {
  /usr/bin/python2 /home/ubuntu/custom_ws/src/roslander_upgrade/scripts/straight_test.py \
    --stop-only --topic /cmd_vel >/dev/null 2>&1 || true
}

kill_pg() {
  local pg="$1"
  if [ -n "$pg" ]; then
    kill -INT "-$pg" 2>/dev/null || true
    sleep 1
    kill -TERM "-$pg" 2>/dev/null || true
    sleep 1
    kill -KILL "-$pg" 2>/dev/null || true
  fi
}

cleanup() {
  if [ "$CLEANED" -eq 1 ]; then
    return 0
  fi
  CLEANED=1
  echo ""
  echo "结束清理：发送零速并关闭本次启动的导航进程..."
  send_zero_brake
  kill_pg "$PP_PGID"
  kill_pg "$NAV_PGID"
  send_zero_brake
  echo "清理完成。launch 日志: $LOG_FILE"
}

trap cleanup EXIT INT TERM

echo "=============================================="
echo " 4_升级全向导航 / mecanum omni navigation"
echo " drive_type:=omni + 优化 TEB/costmap + 原厂 RViz"
echo " 请确认车辆周边安全；未下发目标点前不会运动"
echo "=============================================="

echo "停止自启动 app 节点并释放 rosmaster（与原厂导航一致）..."
sudo systemctl stop start_app_node 2>/dev/null || true
killall -9 rosmaster 2>/dev/null || true
sleep 1

echo "后台启动 mecanum_navigation.launch (map:=explore, root namespace) ..."
set -m
roslaunch roslander_upgrade mecanum_navigation.launch \
  map:=explore robot_name:=/ master_name:=/ \
  >"$LOG_FILE" 2>&1 &
NAV_PID=$!
NAV_PGID="$(ps -o pgid= -p "$NAV_PID" 2>/dev/null | tr -d '[:space:]')"
echo "nav_pid=$NAV_PID nav_pgid=$NAV_PGID"

# Wait for move_base (and therefore costmap/planner) to come up.
READY=0
for _ in $(seq 1 120); do
  if rosnode list 2>/dev/null | grep -qx '/move_base'; then
    READY=1
    break
  fi
  sleep 0.5
done
if [ "$READY" -ne 1 ]; then
  echo "错误: move_base 在等待窗口内未就绪。请查看: $LOG_FILE"
  read -r -n1 -s _key
  exit 1
fi
echo "move_base 已就绪。"

echo "启动 publish_point (enable_navigation:=false，仅用于 RViz 选点) ..."
set -m
roslaunch navigation publish_point.launch \
  enable_navigation:=false robot_name:=/ master_name:=/ \
  >/dev/null 2>&1 &
PP_PID=$!
PP_PGID="$(ps -o pgid= -p "$PP_PID" 2>/dev/null | tr -d '[:space:]')"

echo "启动 RViz（复用原厂导航视图）..."
rviz -d "$RVIZ_CFG"

cleanup
trap - EXIT INT TERM
echo "导航进程已结束。"
echo "按任意键关闭窗口..."
read -r -n1 -s _key
