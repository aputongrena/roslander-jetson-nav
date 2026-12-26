#!/usr/bin/env bash
# Double-click launcher: ROSLander factory open-loop straight test.
# This script never starts heading_hold and sends no commands until the
# Python preflight + visible countdown finish.

set +e

ROS_SETUP="/opt/ros/melodic/setup.bash"
WS_SETUP="/home/ubuntu/custom_ws/devel/setup.bash"
TEST_SCRIPT="/home/ubuntu/custom_ws/src/roslander_upgrade/scripts/straight_test.py"

echo "=============================================="
echo " 1_原厂直线测试 / open_loop"
echo " 默认指令: 0.20 m/s × 10.0 s，名义行程约 2 m"
echo " 请确认车辆前方和周围安全，车轮附近无人"
echo "=============================================="

# ROS Melodic setup scripts are not safe under "set -u".
# shellcheck disable=SC1090
source "$ROS_SETUP"
# shellcheck disable=SC1090
source "$WS_SETUP"
export ROS_MASTER_URI="${ROS_MASTER_URI:-http://localhost:11311}"

/usr/bin/python2 "$TEST_SCRIPT" \
  --topic /cmd_vel \
  --tag open_loop \
  "$@"
TEST_RC=$?

echo ""
echo "测试进程已结束，返回码: $TEST_RC"
echo "CSV 日志目录: /home/ubuntu/straight_test_logs/"
echo "如窗口未自动关闭，可查看上方汇总；按任意键关闭窗口..."
read -r -n1 -s _key
exit "$TEST_RC"
