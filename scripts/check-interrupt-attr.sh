#!/usr/bin/env bash
# 判定工具链对 CH32V203 中断属性的真实支持，并检查项目本身的中断配置。
#
# ★ 为什么不能只看编译是否报错:
#   GCC 对无法识别的 interrupt 属性参数只发一条 -Wattributes 警告，
#   然后静默忽略整个属性，编译照样退出 0，但生成的是普通函数（ret）。
#   本项目在 xPack GCC 下采用标准 interrupt() + 关闭 HPE 的方案：
#     - INTSYSCR(0x804) 必须是 0x1（关闭硬件压栈 HPE，保留中断嵌套）
#     - 不允许残留 WCH-Interrupt-fast 属性
#     - 不允许中断入口使用 naked + 手工 jal/mret
#     - 构建后的每个 *_IRQHandler 必须有栈/ra 保存序言和 mret
#
# 用法:
#   source scripts/env.sh
#   make -C firmware
#   make -C firmware MODE=release
#   scripts/check-interrupt-attr.sh
set -uo pipefail

CROSS="${CROSS_COMPILE:-riscv-none-elf-}"
CC="${CROSS}gcc"
OD="${CROSS}objdump"
ARCH="-march=rv32imac_zicsr_zifencei -mabi=ilp32"

for t in "$CC" "$OD"; do
    command -v "$t" >/dev/null 2>&1 || { echo "找不到 $t —— 请先 source scripts/env.sh" >&2; exit 2; }
done

TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT

echo "编译器: $($CC --version | head -1)"
echo "反汇编: $OD"
echo

# probe <属性实参> <显示名>
# 返回 0 = 生成 mret(可用), 1 = 被忽略(不可用), 2 = 编译失败
probe() {
    local attr="$1" name="$2" src="$TMP/p.c" obj="$TMP/p.o" body

    cat > "$src" <<EOF
extern volatile int g;
__attribute__(($attr)) void target(void) { g++; }
EOF

    if ! "$CC" $ARCH -Os -c "$src" -o "$obj" 2>"$TMP/err"; then
        printf '  %-34s 编译失败\n' "$name"
        sed 's/^/      /' "$TMP/err"
        return 2
    fi

    body="$("$OD" -d "$obj" | awk '/<target>:/{f=1;next} f&&/^[[:space:]]*$/{exit} f{print}')"

    if printf '%s' "$body" | grep -q 'mret'; then
        printf '  %-34s ✅ 生成 mret —— 真正的中断语义\n' "$name"
        return 0
    fi
    if printf '%s' "$body" | grep -qE 'ret([[:space:]]|$)'; then
        printf '  %-34s ❌ 生成 ret —— 属性被静默忽略\n' "$name"
        return 1
    fi
    printf '  %-34s ? 未识别返回指令\n' "$name"
    return 1
}

echo "探测:"
probe 'interrupt("WCH-Interrupt-fast")' 'interrupt("WCH-Interrupt-fast")'; WCH=$?
probe 'interrupt()'                     'interrupt()  [标准]';               PLAIN=$?
echo

issues=0

echo "项目检查:"

if grep -RInE --exclude-dir=build --include='*.c' --include='*.h' --include='*.S' \
        '__attribute__[[:space:]]*\(\([[:space:]]*naked' firmware; then
    echo "  ❌ 发现 naked 中断属性（必须使用标准 interrupt()）"
    issues=1
else
    echo "  ✅ 未发现 naked 中断属性"
fi

if grep -RIn --exclude-dir=build --include='*.c' --include='*.h' --include='*.S' \
        'WCH-Interrupt-fast' firmware; then
    echo "  ❌ 发现 WCH-Interrupt-fast 残留属性"
    issues=1
else
    echo "  ✅ 未发现 WCH-Interrupt-fast 属性"
fi

hpe_check() {
    awk '
        /^[[:space:]]*li[[:space:]]+t0,[[:space:]]*/ { last=$0 }
        /^[[:space:]]*csrw[[:space:]]+0x804/ {
            seen=1
            if (last !~ /li[[:space:]]+t0,[[:space:]]*0x1([^0-9A-Fa-f]|$)/) {
                printf("    ❌ %s:%d: csrw 0x804 前的 t0 不是 0x1（HPE 必须关闭）\n", FILENAME, NR)
                bad=1
            }
        }
        END {
            if (!seen) {
                printf("    ❌ %s: 未找到 csrw 0x804\n", FILENAME)
                bad=1
            }
            exit bad
        }
    ' "$1"
}

for f in firmware/startup_ch32v20x_D6.S firmware/boot_startup_ch32v20x_D6.S; do
    if [ ! -f "$f" ]; then
        echo "  ❌ 缺少启动文件: $f"
        issues=1
        continue
    fi
    if hpe_check "$f"; then
        echo "  ✅ $f: csrw 0x804 前为 li t0,0x1（HPE 关闭）"
    else
        issues=1
    fi
done

ELF_LIST=()
for e in firmware/build/firmware_debug.elf firmware/build/release/firmware_release.elf; do
    if [ -f "$e" ]; then
        ELF_LIST+=("$e")
    fi
done

if [ "${#ELF_LIST[@]}" -eq 0 ]; then
    echo "  ❌ 没有找到构建产物 ELF；请先 make 后再检查反汇编"
    issues=1
else
    HANDLERS="$(grep -RhoE --exclude-dir=build --include='*.c' \
        '[A-Za-z_][A-Za-z0-9_]*_IRQHandler[[:space:]]*\([[:space:]]*void[[:space:]]*\)' firmware |
        sed -E 's/[[:space:]]*\(.*//' | sort -u)"

    if [ -z "$HANDLERS" ]; then
        echo "  ❌ 未从源码中找到 *_IRQHandler"
        issues=1
    else
        for e in "${ELF_LIST[@]}"; do
            echo "  ELF: $e"
            for h in $HANDLERS; do
                body="$("$OD" -d "$e" --disassemble="$h" 2>/dev/null)"
                if ! printf '%s\n' "$body" | grep -q "<$h>:"; then
                    echo "    ❌ $h: ELF 中不存在"
                    issues=1
                elif ! printf '%s\n' "$body" | grep -q 'mret'; then
                    echo "    ❌ $h: 未以 mret 返回"
                    issues=1
                elif ! printf '%s\n' "$body" | grep -qE 'addi[[:space:]]+sp,sp,-'; then
                    echo "    ❌ $h: 缺少栈帧保存序言"
                    issues=1
                elif ! printf '%s\n' "$body" | grep -qE '\bsw[[:space:]]+ra,'; then
                    echo "    ❌ $h: 缺少 ra 保存"
                    issues=1
                elif ! printf '%s\n' "$body" | grep -qE '\blw[[:space:]]+ra,'; then
                    echo "    ❌ $h: 缺少 ra 恢复"
                    issues=1
                else
                    echo "    ✅ $h: 保存/恢复序言 + mret"
                fi
            done
        done
    fi
fi

if [ "$PLAIN" -ne 0 ]; then
    echo "  ❌ 工具链不支持标准 interrupt()，无法构建安全的中断入口"
    issues=1
else
    echo "  ✅ 工具链支持标准 interrupt()"
fi

if [ "$WCH" -eq 0 ]; then
    echo "  ℹ️ 工具链支持 WCH-Interrupt-fast，但本项目仍使用标准 interrupt() + HPE 关闭方案"
else
    echo "  ℹ️ WCH-Interrupt-fast 不被支持；本项目使用的标准 interrupt() + HPE 关闭方案可用"
fi

echo
if [ "$issues" -eq 0 ]; then
    echo "✅ 项目中断配置检查通过：HPE 关闭、无 naked/WCH 属性、构建产物保存/恢复序言与 mret 正常。"
    exit 0
fi
echo "❌ 项目中断配置检查失败，请修复上述问题。"
exit 1
