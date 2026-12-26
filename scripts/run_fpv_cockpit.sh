#!/usr/bin/env bash
# 桌面 7 号图标 / 开机自启脚本：FPV 网页驾驶舱 2.1 托管服务。
# 启动带安全模式控制 API 的轻量多线程 Python 3 服务，自身不发布任何底盘或舵机指令。

set +e

SCRIPT_DIR="/home/ubuntu/custom_ws/src/roslander_upgrade/scripts"
WEB_DIR="/home/ubuntu/custom_ws/src/roslander_upgrade/web"
SERVER_PY="$SCRIPT_DIR/fpv_cockpit_server.py"
PREF_PORT="${FPV_PORT:-8889}"

if [ ! -f "$WEB_DIR/fpv_cockpit.html" ]; then
  echo "错误: 找不到 $WEB_DIR/fpv_cockpit.html"
  echo "按任意键关闭窗口..."
  read -r -n1 -s _key
  exit 1
fi

if [ ! -f "$SERVER_PY" ]; then
  echo "错误: 找不到 $SERVER_PY"
  echo "按任意键关闭窗口..."
  read -r -n1 -s _key
  exit 1
fi

# 自动检测端口是否被占用（默认 8889，避开系统 jupyter-lab 8888；启用 SO_REUSEADDR）
PORT="$(/usr/bin/python3 - "$PREF_PORT" <<'PY'
import socket, sys
pref = int(sys.argv[1])
def is_free(p):
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        s.bind(("0.0.0.0", p))
        return True
    except OSError:
        return False
    finally:
        s.close()

if is_free(pref):
    print(pref)
else:
    for cand in range(pref + 1, pref + 20):
        if is_free(cand):
            print(cand)
            break
    else:
        print(pref)
PY
)"

ETH_IP="$(ip -4 addr show eth0 2>/dev/null | awk '/inet /{print $2}' | cut -d/ -f1 | head -n1)"
WLAN_IP="$(ip -4 addr show wlan0 2>/dev/null | awk '/inet /{print $2}' | cut -d/ -f1 | head -n1)"
ETH_IP="${ETH_IP:-192.168.137.155}"
WLAN_IP="${WLAN_IP:-192.168.149.1}"

echo "============================================================"
echo " 7_FPV网页驾驶舱 2.1（纯离线 + 安全 AI 模式遥控 API）"
echo "============================================================"
if [ "$PORT" != "$PREF_PORT" ]; then
  echo " [提示] 端口 $PREF_PORT 已被占用（如系统 jupyter-lab），"
  echo "        已自动切换到空闲端口: $PORT"
  echo "        如需强制指定端口，可运行: FPV_PORT=8890 bash $0"
  echo "------------------------------------------------------------"
fi
echo " 托管目录: $WEB_DIR"
echo " 监听地址: 0.0.0.0:$PORT"
echo ""
echo " 电脑有线直连访问:"
echo "   http://${ETH_IP}:${PORT}/fpv_cockpit.html"
echo ""
echo " 手机/电脑无线访问（连接机器人热点或同局域网）:"
echo "   http://${WLAN_IP}:${PORT}/fpv_cockpit.html"
echo ""
echo " 依赖服务自检:"
ss -tln 2>/dev/null | grep -q ":9090 " && echo "   [OK] rosbridge_websocket (9090) 正在监听" || echo "   [!!] 未检测到 9090 端口 (rosbridge)"
ss -tln 2>/dev/null | grep -q ":8080 " && echo "   [OK] web_video_server   (8080) 正在监听" || echo "   [!!] 未检测到 8080 端口 (web_video_server)"
echo ""
echo " 按 Ctrl+C 干净退出 HTTP 服务"
echo "============================================================"

SERVER_PID=""
cleanup() {
  if [ -n "$SERVER_PID" ]; then
    kill -TERM "$SERVER_PID" 2>/dev/null || true
    wait "$SERVER_PID" 2>/dev/null || true
    SERVER_PID=""
  fi
  echo ""
  echo "FPV 网页驾驶舱服务已干净退出。"
}
trap cleanup EXIT INT TERM

/usr/bin/python3 "$SERVER_PY" --host 0.0.0.0 --port "$PORT" --web-dir "$WEB_DIR" &
SERVER_PID=$!
wait "$SERVER_PID"

cleanup
trap - EXIT INT TERM
