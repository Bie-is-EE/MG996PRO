#!/bin/bash
# 启动 MG996Pro 烧录上位机（浏览器界面）
cd "$(dirname "$0")/.." || exit 1
PORT="${1:-${FLASH_UI_PORT:-8082}}"

if ! python3 -c "import serial" >/dev/null 2>&1; then
    echo "缺少 pyserial，请先执行: python3 -m pip install -r flash_ui/requirements.txt"
    exit 1
fi

# 杀掉旧的 flash_server 实例，避免端口/串口占用。
for pid in $(ps -eo pid,comm,args | awk '$2=="python3" && /flash_server\.py/ {print $1}'); do
    kill -9 "$pid" 2>/dev/null
done
sleep 1

nohup env FLASH_UI_PORT="$PORT" python3 -u flash_ui/flash_server.py \
    --port "$PORT" --no-browser > "/tmp/flash_ui_${PORT}.log" 2>&1 &
sleep 1

head -4 "/tmp/flash_ui_${PORT}.log" 2>/dev/null
echo "-----------------------------------------"
echo "打开浏览器: http://127.0.0.1:${PORT}"
echo "日志: /tmp/flash_ui_${PORT}.log"
echo "串口打不开时: 安装 tools/*.rules 并重载 udev，或检查端口是否被占用"
