#!/usr/bin/env bash
# 克隆 WCH 官方 CH32V20x SDK/EVT 到 <项目>/sdk/ch32v20x
set -euo pipefail

MG_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DEST="$MG_ROOT/sdk"
REPO="${REPO:-https://github.com/openwch/ch32v20x}"
PROXY="${PROXY:-}"

mkdir -p "$DEST"

if [ -d "$DEST/ch32v20x/.git" ]; then
    echo ">>> 已存在, 执行 git pull"
    git -C "$DEST/ch32v20x" pull --ff-only
else
    echo ">>> 克隆 $REPO"
    if ! git clone --depth 1 "$REPO" "$DEST/ch32v20x" 2>/dev/null; then
        if [ -n "$PROXY" ]; then
            git -c http.proxy="$PROXY" clone --depth 1 "$REPO" "$DEST/ch32v20x"
        else
            echo "!!! 克隆失败; 可设置 PROXY=http://主机:端口 后重试" >&2
            exit 1
        fi
    fi
fi

echo
echo ">>> SDK 就位: $DEST/ch32v20x"
echo
echo "CH32V203F8U6 相关文件(已核实):"
echo "  启动文件 : EVT/EXAM/SRC/Startup/startup_ch32v20x_D6.S"
echo "             头注释明确列出 CH32V203F8 / G8 / K8 / C8 / F6 / G6 / C6"
echo "  链接脚本 : EVT/EXAM/SRC/Ld/Link.ld"
echo "             其中 64K FLASH / 20K RAM 一组默认生效, 正合 F8U6, 无需修改"
