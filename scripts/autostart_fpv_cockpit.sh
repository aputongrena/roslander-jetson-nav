#!/usr/bin/env bash
# 开机后台自启 8889 离线 FPV 网页驾驶舱（防重复启动）
if ss -tln 2>/dev/null | grep -q ":8889 "; then
  exit 0
fi
export FPV_PORT=8889
setsid nohup bash /home/ubuntu/custom_ws/src/roslander_upgrade/scripts/run_fpv_cockpit.sh \
  </dev/null >"$HOME/fpv_cockpit.log" 2>&1 &
