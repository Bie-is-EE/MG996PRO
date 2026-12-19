#!/usr/bin/env bash
# 从 WCH 官方源码编译带 WCH-LinkE 支持的 OpenOCD 到 <项目>/tools/openocd-wch/
#
# 本脚本对应【已实际验证成功】的配方(OpenOCD 0.11.0+dev-g2b6802d)。
#
# 踩过的四个坑:
#   1. wlinke 驱动默认不编译 —— configure.ac 里 build_wlinke 默认 no,
#      必须显式 --enable-wlinke,否则编出来不认识 WCH-LinkE。
#   2. 这份 fork 内嵌的 jimtcl 缺少 configure / Makefile.in(从未提交),
#      且 bootstrap.tcl 无法生成它们 —— 需换成上游 0.80 的完整副本。
#   3. 内嵌 libjaylink 也是不完整副本(缺 libjaylink.pc.in / version.h.in /
#      Doxyfile.in),bootstrap 会在这一步失败 —— 用 --disable-internal-libjaylink 跳过。
#   4. 该 fork 的 AC_DEFINE(BUILD_CH347) 与 automake 条件不一致,
#      默认配置下会产生对 ch347_adapter_driver 的未定义引用 —— 用 --disable-ch347。
set -euo pipefail

MG_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DEST="$MG_ROOT/tools"
SRC="$DEST/wch-openocd"
PREFIX="$DEST/openocd-wch"
REPO="${REPO:-https://github.com/cjacker/wch-openocd}"
JIM_REPO="${JIM_REPO:-https://github.com/msteveb/jimtcl}"
JIM_TAG="${JIM_TAG:-0.80}"
PROXY="${PROXY:-}"

git_clone() { # <repo> <dest> [extra args...]
    local repo="$1" dest="$2"; shift 2
    if [ -n "$PROXY" ]; then
        git -c http.proxy="$PROXY" clone --depth 1 "$@" "$repo" "$dest" 2>/dev/null \
            || git -c http.proxy="$PROXY" clone --depth 1 "$@" "$repo" "$dest"
    else
        git clone --depth 1 "$@" "$repo" "$dest" 2>/dev/null \
            || git clone --depth 1 "$@" "$repo" "$dest"
    fi
}

mkdir -p "$DEST"

if [ -x "$PREFIX/bin/openocd" ]; then
    echo ">>> 已安装, 跳过: $PREFIX/bin/openocd"
    "$PREFIX/bin/openocd" --version 2>&1 | head -1
    exit 0
fi

echo ">>> 编译依赖(需要 sudo, 若已装可注释掉)"
sudo apt install -y build-essential autoconf automake libtool libtool-bin \
                    pkg-config texinfo libusb-1.0-0-dev

# ── 源码 ────────────────────────────────────────────────────────────
if [ ! -d "$SRC/.git" ]; then
    echo ">>> 克隆 $REPO"
    git_clone "$REPO" "$SRC"
else
    echo ">>> 已存在源码"
fi

cd "$SRC"

# ── 坑2: 补齐 jimtcl 的 configure / Makefile.in ──────────────────────
if [ ! -f jimtcl/configure ] || [ ! -f jimtcl/Makefile.in ]; then
    echo ">>> jimtcl 缺少 configure/Makefile.in, 换成上游 $JIM_TAG 完整副本"
    rm -rf "/tmp/jimtcl-$JIM_TAG"
    git_clone "$JIM_REPO" "/tmp/jimtcl-$JIM_TAG" --branch "$JIM_TAG"
    rm -rf jimtcl.vendored-orig
    mv jimtcl jimtcl.vendored-orig
    cp -a "/tmp/jimtcl-$JIM_TAG" jimtcl
    rm -rf jimtcl/.git
fi

# ── bootstrap (libjaylink 那一步会失败, 属预期) ──────────────────────
echo ">>> bootstrap(末端 libjaylink/autogen.sh 报错属正常)"
./bootstrap 2>&1 | tail -5 || true
[ -f configure ] || { echo "!!! 顶层 configure 未生成, 中止" >&2; exit 1; }

# ── configure ───────────────────────────────────────────────────────
echo ">>> configure"
./configure --prefix="$PREFIX" \
            --enable-wlinke \
            --disable-ch347 \
            --disable-internal-libjaylink \
            --disable-werror

grep -q "define BUILD_WLINKE 1" config.h || { echo "!!! wlinke 未启用" >&2; exit 1; }
echo "    BUILD_WLINKE=1 OK"

# ── build & install ─────────────────────────────────────────────────
echo ">>> make"
make -j"$(nproc)"

echo ">>> make install"
make install

echo
echo ">>> 完成: $PREFIX/bin/openocd"
"$PREFIX/bin/openocd" --version 2>&1 | head -1
echo ">>> 验证 wlinke 驱动:"
strings "$PREFIX/bin/openocd" | grep -mx wlinke && echo "    OK"
echo
echo ">>> 还差一步 USB 权限(需 sudo):"
echo "    sudo cp tools/50-wch-link.rules /etc/udev/rules.d/50-wch-link.rules"
echo "    sudo udevadm control --reload-rules && sudo udevadm trigger"
