#!/usr/bin/env bash
# 开机启用 7 寸屏 X11 DPMS 120 秒无操作自动息屏（触控即亮）
sleep 8
export DISPLAY="${DISPLAY:-:0}"
if [ -f /run/user/1000/gdm/Xauthority ]; then
  export XAUTHORITY=/run/user/1000/gdm/Xauthority
elif [ -f "$HOME/.Xauthority" ]; then
  export XAUTHORITY="$HOME/.Xauthority"
fi
xset s 120 120
xset +dpms
xset dpms 120 120 120
