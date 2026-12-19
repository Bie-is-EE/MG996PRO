#!/usr/bin/env bash
# 判定工具链对 CH32V203 中断属性的**真实**支持情况。
#
# ★ 重要 ── 为什么不能只看编译是否报错:
#   GCC 对无法识别的 interrupt 属性参数, 只发一条 -Wattributes 警告,
#   然后【静默忽略】整个属性。编译照样成功(退出码 0),
#   但生成的是普通函数 —— 以 ret 返回, 而不是中断要求的 mret。
#   配上启动文件里开启的硬件压栈(HPE), 一进中断必跑飞。
#   所以必须反汇编检查返回指令, 不能只看退出码。
#
# 用法: source scripts/env.sh && scripts/check-interrupt-attr.sh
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

    # 提取 target 函数体的反汇编(遇到空行即函数结束)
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

echo "------------------------------------------------------------"
echo "判定:"

if [ "$WCH" -eq 0 ]; then
    echo "  ✅ 支持 WCH-Interrupt-fast —— 可直接使用 WCH 官方 SDK 原样编译,"
    echo "     并保留启动文件中 INTSYSCR=0x3 (硬件压栈 HPE 开启)。"
    exit 0
fi

if [ "$PLAIN" -ne 0 ]; then
    echo "  ❌ 连标准 interrupt() 都不可用 —— 工具链不正常, 请检查安装。"
    exit 2
fi

cat <<'EOF'
  ⚠️  WCH-Interrupt-fast 不被支持
      (本机实测: xPack riscv-none-elf-gcc 12.2.0 只警告并静默忽略)
      必须走降级方案 —— 以下两条必须【同时】做, 只做一条会一进中断就跑飞:

  1) 关闭硬件压栈(HPE)
     启动文件 startup_ch32v20x_D6.S 中原文为:

         /* Enable interrupt nesting and hardware stack */
             li t0, 0x3
             csrw 0x804, t0

     CSR 0x804 = INTSYSCR, bit0 = 中断嵌套(INESTEN), bit1 = 硬件压栈(HPE)。
     改成 `li t0, 0x1` —— 保留中断嵌套, 只关掉硬件压栈。

  2) 替换中断属性
     grep -rl 'WCH-Interrupt-fast' . | xargs sed -i \
         's/interrupt("WCH-Interrupt-fast")/interrupt()/g'

  本工程 firmware/ 下已完成上述两条。
  改完务必重新执行本脚本, 或直接反汇编确认中断函数以 mret 结尾。
EOF
exit 1
