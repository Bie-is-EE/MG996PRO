#!/usr/bin/env bash
# WCH-LinkE + OpenOCD: 烧写 / 校验 / 复位 / GDB 调试
#
# ── 前置条件 ─────────────────────────────────────────────────────────
# 1. OpenOCD 必须是带 wlinke 驱动的 WCH 版本, 且编译时加了 --enable-wlinke
#      官方源码: https://github.com/cjacker/wch-openocd
#      编译:     ./configure --prefix=... --enable-wlinke
#    注意: jnk0le/openocd-wch 的 release 只有 Windows 二进制, Linux 需自行编译。
#
# 2. WCH-LinkE 固件建议 >= v2.11
#
# 3. udev 规则(否则普通用户打不开设备)。
#    实测 VID:PID = 1a86:8010
#    (见 wch-openocd/src/jtag/drivers/wlinke.c 的 wlink_vids/wlink_pids):
#        /etc/udev/rules.d/50-wch-link.rules
#        SUBSYSTEM=="usb", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="8010", MODE="0666"
#
# ── 说明 ────────────────────────────────────────────────────────────
# WCH 的 target/wch-riscv.cfg 内部已包含:
#     adapter driver wlinke
#     adapter speed 6000
#     transport select sdi
# 所以【不需要】再指定 interface/*.cfg —— 该仓库里也没有 wlink.cfg。
#
# 用法:
#   scripts/debug.sh flash  firmware/build/firmware_debug.elf
#   scripts/debug.sh verify firmware/build/firmware_debug.elf
#   scripts/debug.sh reset
#   scripts/debug.sh gdb    firmware/build/firmware_debug.elf
set -euo pipefail

OPENOCD_BIN="${OPENOCD_BIN:-openocd}"
TARGET_CFG="${TARGET_CFG:-target/wch-riscv.cfg}"
GDB_BIN="${GDB_BIN:-${CROSS_COMPILE:-riscv-none-elf-}gdb}"

MG_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

command -v "$OPENOCD_BIN" >/dev/null 2>&1 || {
    echo "找不到 openocd: $OPENOCD_BIN" >&2
    echo "Linux 下需从 WCH 官方源码编译(务必带 --enable-wlinke):" >&2
    echo "  scripts/build-openocd.sh" >&2
    exit 2
}

OCD_ARGS=(-f "$TARGET_CFG")

ACTION="${1:-}"
case "$ACTION" in
    flash)
        ELF="${2:?用法: debug.sh flash <file.elf|file.hex|file.bin>}"
        exec "$OPENOCD_BIN" "${OCD_ARGS[@]}" \
            -c "program $ELF verify reset exit"
        ;;
    verify)
        ELF="${2:?用法: debug.sh verify <file.elf>}"
        exec "$OPENOCD_BIN" "${OCD_ARGS[@]}" \
            -c "init" -c "halt" -c "verify_image $ELF" -c "reset" -c "exit"
        ;;
    reset)
        exec "$OPENOCD_BIN" "${OCD_ARGS[@]}" -c "init" -c "reset" -c "exit"
        ;;
    gdb)
        ELF="${2:?用法: debug.sh gdb <file.elf>}"
        command -v "$GDB_BIN" >/dev/null 2>&1 || { echo "找不到 $GDB_BIN" >&2; exit 2; }
        "$OPENOCD_BIN" "${OCD_ARGS[@]}" &
        OCD_PID=$!
        trap 'kill $OCD_PID 2>/dev/null || true' EXIT
        sleep 1
        exec "$GDB_BIN" "$ELF" \
            -ex "target extended-remote localhost:3333" \
            -ex "monitor reset halt" \
            -ex "load"
        ;;
    *)
        sed -n '24,31p' "$0"
        exit 1
        ;;
esac
