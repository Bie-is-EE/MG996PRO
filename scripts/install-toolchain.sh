#!/usr/bin/env bash
# 下载并安装 xPack riscv-none-elf-gcc 12.2.0-1 到 <项目>/tools/
# 无需 root。不要用 apt 的 gcc-riscv64-unknown-elf(缺 newlib)。
set -euo pipefail

VER="12.2.0-1"
BASE="xpack-riscv-none-elf-gcc-${VER}"
URL="https://github.com/xpack-dev-tools/riscv-none-elf-gcc-xpack/releases/download/v${VER}/${BASE}-linux-x64.tar.gz"
PROXY="${PROXY:-}"

MG_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DEST="$MG_ROOT/tools"
mkdir -p "$DEST"
cd "$DEST"

if [ -x "$DEST/$BASE/bin/riscv-none-elf-gcc" ]; then
    echo "工具链已就绪: $DEST/$BASE"
    "$DEST/$BASE/bin/riscv-none-elf-gcc" --version | head -1
    exit 0
fi

if [ ! -s "${BASE}.tar.gz" ]; then
    echo ">>> 下载 $URL"
    echo "    (约 461 MiB)"
    if ! curl -fL --retry 3 --connect-timeout 15 -o "${BASE}.tar.gz" "$URL"; then
        if [ -n "$PROXY" ]; then
            echo ">>> 直连失败, 改走代理 $PROXY"
            curl -fL --retry 3 --connect-timeout 15 -x "$PROXY" -o "${BASE}.tar.gz" "$URL"
        else
            echo "!!! 下载失败; 可设置 PROXY=http://主机:端口 后重试" >&2
            exit 1
        fi
    fi
fi

echo ">>> 校验 sha256"
if curl -fsSL -o "${BASE}.tar.gz.sha" "${URL}.sha"; then
    EXPECT="$(awk '{print $1}' "${BASE}.tar.gz.sha")"
    ACTUAL="$(sha256sum "${BASE}.tar.gz" | awk '{print $1}')"
    if [ "$EXPECT" != "$ACTUAL" ]; then
        echo "!!! sha256 不匹配, 中止" >&2
        echo "    期望: $EXPECT" >&2
        echo "    实际: $ACTUAL" >&2
        exit 1
    fi
    echo "    sha256 OK"
else
    echo "    (取不到 .sha, 跳过校验)"
fi

echo ">>> 解压"
tar xzf "${BASE}.tar.gz"
rm -f "${BASE}.tar.gz.sha"

echo ">>> 完成"
"$DEST/$BASE/bin/riscv-none-elf-gcc" --version | head -1
echo
echo "接下来: source scripts/env.sh"
