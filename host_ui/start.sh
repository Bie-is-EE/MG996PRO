#!/bin/bash
# 启动上位机: 页面顶部手动选择串口/连接/断开, 后台运行
#   用法: host_ui/start.sh [HTTP端口]
cd "$(dirname "$0")/.." || exit 1
PORT="${1:-8081}"

if ! python3 -c "import serial" >/dev/null 2>&1; then
    echo "缺少 pyserial，请先执行: python3 -m pip install -r host_ui/requirements.txt"
    exit 1
fi

# 杀掉旧实例(只杀 python3 的 plot_server, 不误伤当前 shell)
for pid in $(ps -eo pid,comm,args | awk '$2=="python3" && /plot_server/ {print $1}'); do
    kill -9 "$pid" 2>/dev/null
done
sleep 1

TELE=${TELE_BAUD:-4000000}
nohup env TELE_BAUD="$TELE" python3 -u host_ui/plot_server.py '' '' "$PORT" > /tmp/plot${PORT}.log 2>&1 &
sleep 3

head -3 /tmp/plot${PORT}.log
echo "遥测波特率: ${TELE:-4000000}"
echo "串口打不开时: 安装 tools/*.rules 到 /etc/udev/rules.d/ 并重载 udev"
echo "-----------------------------------------"
echo "打开浏览器: http://127.0.0.1:${PORT}"
