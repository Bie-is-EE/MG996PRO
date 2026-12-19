#!/usr/bin/env bash
# CH32V203F8U6 开发环境变量
# 用法: source scripts/env.sh
#
# 注意: 本文件只设置环境变量, 不修改任何全局配置。

MG_ROOT="${MG_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
export MG_ROOT

# ---- 工具链 (xPack riscv-none-elf-gcc 12.2.0-1) ----
MG_TOOLCHAIN="$MG_ROOT/tools/xpack-riscv-none-elf-gcc-12.2.0-1"
if [ -d "$MG_TOOLCHAIN/bin" ]; then
    export MG_TOOLCHAIN
    export PATH="$MG_TOOLCHAIN/bin:$PATH"
    export CROSS_COMPILE="riscv-none-elf-"
else
    echo "警告: 未找到工具链 $MG_TOOLCHAIN" >&2
    echo "      请先运行 scripts/install-toolchain.sh" >&2
fi

# ---- 目标芯片: CH32V203F8U6 (QFN20, 64KB Flash / 20KB SRAM) ----
# GCC 12+ 必须显式声明 _zicsr, 否则 SDK 里的 csrr/csrw 汇编不过
export MCU_ARCH="-march=rv32imac_zicsr_zifencei"
export MCU_ABI="-mabi=ilp32"
export MCU_FLAGS="$MCU_ARCH $MCU_ABI -msmall-data-limit=8 -mno-save-restore -mcmodel=medany"

# ---- 烧写/调试 ----
export WCH_LINK_SERIAL="${WCH_LINK_SERIAL:-/dev/ttyACM0}"

echo "MG_ROOT       = $MG_ROOT"
echo "CROSS_COMPILE = ${CROSS_COMPILE:-<未设置>}"
if [ -n "${CROSS_COMPILE:-}" ]; then
    "${CROSS_COMPILE}gcc" --version | head -1
else
    echo "工具链尚未就绪: 请先运行 scripts/install-toolchain.sh"
fi
