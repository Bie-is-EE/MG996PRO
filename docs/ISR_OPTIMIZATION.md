# ISR 中断负载优化记录

> 目标: 把 TIM3 中断的执行时间压到 50 µs 预算以内，消除因中断超时引起的
> 编码器采样率下降、通信超时、以及主循环停顿。
>
> 历史结论（20 kHz 电流环版本）: 峰值从 **144 µs 降到 51~59 µs**，主循环停顿
> 从 5.15 ms 降到 0.6~2.15 ms，TIME OUT 消除。当时还差 1~9 µs，计划用
> 第 7.2 节的“电流环降到 10 kHz”解决。
>
> 当前状态（2026-12-18）: 第 7.2 节方案已实施（`e1b7ac7` 等）。电流环现为
> **10 kHz**，并与编码器/外环拍错相；电流平均窗口扩到 100 µs。下面 51~59 µs
> 的分布是改造前的历史测量，10 kHz 版本的完整 ISR 分布尚未重新采集。

---

## 1. 中断结构（144 MHz / 中心对齐）

```
PWM: TIM3 中心对齐 20 kHz, ARR = 3599
     → 硬件 update 事件 40 kHz（每周期两次）

ISR 里的分频链:
  40 kHz  →  s_ctrl_div (mod 4, ==1)  →  电流环 10 kHz
          →  ENC_TICK_DIV=10  →  编码器 4 kHz
          →  CTRL_TICK_DIV=4  →  速度环 1 kHz
          →  s_pos_div 8 分频  →  位置环 500 Hz（与速度环错相）
```

**关键点: 位置环与速度环错相运行**

```c
if(++s_tick_div >= 4) { ctrl_vel_step(); }        // 第 4、8、12... 个编码器样本
if(++s_pos_div  >= 8) { ctrl_pos_step(); }        // 第 5、13、21... 个（初值 5）
```

两者都在编码器拍上（反馈新鲜），但不在同一拍，单次中断不同时承担两个环。

**电流环与编码器/外环错相：** 电流环在奇数次 update（第 1、5、9… 次）执行，
编码器每 10 次才读一次（第 10、20… 次，偶数），速度环和位置环又位于编码器拍内，
所以电流拍不再与编码器或外环叠加。

---

## 2. 测量方法（重要，避免踩坑）

### 2.1 不要用 DXL 寄存器做诊断

**地址 224~251 是 Indirect Data 区**，读这些地址会被转发到
`Indirect Address` 指向的目标。固件现在按官方默认初始化：
Indirect Address 1..28 = 224..251、Indirect Data = 0，目标限制为 RAM 区 64~251；
默认自映射时 Indirect Data 区可作为普通 RAM。旧版本未初始化时曾读到
**0xB0 / 0xB0B0** 之类的垃圾值。

> 这个坑让本项目的多次调试得出错误结论（反复出现的 "176" 假值都是它）。

**诊断寄存器只保留 165~166 的 DriveMode 原始编码器角度**（避开 168~223 Indirect Address
和 224~251 Indirect Data）；148~161 已改作 RAM 控制参数，旧的 CRC 计数/主循环间隔等
诊断字段不再从 DXL 暴露，性能数据应通过 debug 串口遥测读取。

### 2.2 推荐: 用 debug 串口传数据

`USART2`（PA2, 115200）→ WCH-Link CDC → `/dev/ttyACM1`，带宽足够，
不影响实时性，能看到**完整分布**而不是只有最大值。

```c
// ISR 里只做: 读一次 TIM4 + 存一个字节（约 0.1 µs）
{ uint16_t d = (uint16_t)((uint32_t)(TIM4->CNT) - _t0);
  static uint8_t skip = 0u;
  if(++skip >= 8u) { skip = 0u;                 // 每 8 次采一个
    if(g_trace_len < 2047u)
        g_trace_buf[g_trace_len++] = (uint8_t)(d > 255u ? 255u : d); } }

// 主循环里慢慢发出去（TXE 轮询，一次一个字节，不阻塞中断）
```

PC 侧用 pyserial 读 2048 字节，统计 最小/中位/90%/99%/最大 与超限占比。

**注意:**
- 计时变量必须是 **16 位**。早期用 `uint8_t` 时 >255 µs 会截断，得到"看起来合理"的假值。
- 嵌套计时的括号作用域极易写错（本项目错过三次），**只信最外层 ISR 总时长**。

---

## 3. 各段耗时（144 MHz，单位 µs，20 kHz 电流环版本的历史最大值）

> 单次耗时来自 20 kHz 电流环版本；10 kHz 版本还调整了执行频率、相位关系和
> 电流平均窗口（`CUR_MAX_N` 16 → 56），单次耗时与完整分布均未重新测量。

| 段 | 单次耗时（历史） | 当前执行频率 |
|---|---|---|
| `sens_cur_avg_isr`（电流 DMA 平均） | 3~4 | 10 kHz |
| `sens_cur_hold` | 1 | 10 kHz |
| `ctrl_step`（电流环 PID） | 18~20 | 10 kHz |
| `sens_enc_read_raw`（编码器 SPI 阻塞读） | 9 | 4 kHz |
| `sens_pll_step`（速度 PLL） | ~7 | 4 kHz |
| `ctrl_vel_step`（速度环 PID） | ~17 | 1 kHz |
| `ctrl_pos_step`（位置环 PID） | ~17 | 500 Hz |

**20 kHz 版本的中断类型与耗时（历史）:**

```
纯电流拍 (80%):   3 + 1 + 18        ≈ 22 µs
编码器拍 (10%):   + 9 (SPI) + 7 (PLL) ≈ 38 µs
速度拍  (2.5%):   + 17              ≈ 55 µs
位置拍  (2.5%):   + 17（错相后不同拍）≈ 54 µs
```

当前 10 kHz 结构下，电流环、速度环/位置环和编码器已经彼此错开，以上“电流 + 外环”
叠加的峰值情形不再出现；但新的峰值需要用同样的方法重新测量。

---

## 4. 实测分布（20 kHz 电流环版本，历史数据）

每工况 2048 个样本，每 8 次中断采一个：

| 工况 | 最小 | 中位 | 90% | 99% | 最大 | 超 50µs 占比 |
|---|---|---|---|---|---|---|
| 扭矩关 | 12 | 12 | 31 | 31 | 31 | 0% |
| 位置/静止 | 12 | 22 | 51 | 52 | 52 | 20% |
| 位置/慢速往复 | 21 | 22 | 51 | 52 | 53 | 21% |
| 位置/快速往复 | 21 | 22 | 51 | 52 | 55 | 20% |
| 速度 40 rpm | 22 | 24 | 56 | 57 | 57 | 21% |
| 速度 80 rpm | 23 | 26 | 58 | 58 | 59 | 20% |

**重要观察:** "超 50 µs 占比"恒为 20~21%，与运动状态**无关**，
只取决于"哪些环在同一拍执行"。所以这不是负载问题，而是结构问题。

> 以上为 20 kHz 版本的测量结果；10 kHz 版本尚未重新采集完整分布。

---

## 5. 有效的优化（按收益排序）

### 5.1 主频 96 → 144 MHz

**峰值 144 → 97 µs。**

时钟树（实测确认）:

```
SYSCLK = 144 MHz
  HSI 8M → EXTEN_PLL_HSI_PRE 使能(x2) = 16M
         → PLLSRC_HSI_Div2 (/2)       = 8M
         → PLLMULL18 (x18)            = 144M
APB2 = /2 = 72 MHz  →  ADC /6 = 12 MHz, SPI1 /8 = 9 MHz
APB1 = 144 MHz      →  TIM3 ARR 3599 (20 kHz), TIM4 /144 (1 MHz)
```

**踩过的坑:**

| 坑 | 后果 |
|---|---|
| ADC 用 `PCLK2_Div8`（144/8 = 18 MHz > 14 MHz 上限） | 必须改 `Div6`；ADC 没有 Div12 档 |
| 以为 APB1 是 72 MHz（`PPRE1_DIV2`） | 实测是 144 MHz，TIM3 的 ARR 必须用 3599 而不是 1799 |
| 用不存在的寄存器验证 | 误判"ADC/编码器全坏"，实际是自己的验证方法错 |

### 5.2 电流平均每次最多 56 个样本

`sens_cur_avg_isr()` 平时每拍只有几个新样本；但长时间阻塞（如 Flash 保存 ~100 ms）
后 DMA 环会积压上千个样本，一次追平实测 **92 µs**。

20 kHz 版本把上限设为 16 个样本，该段从 27~92 µs 降到 4 µs。当前 10 kHz
电流环每拍 100 µs，ADC 约 487 kHz，约 49 个样本；`CUR_MAX_N` 已提高到 56
（约 115 µs，`CUR_NSAMP=64`），既覆盖完整窗口，又保留追平上限。

```c
if(n > CUR_MAX_N) {          /* 当前 CUR_MAX_N = 56 */
    s_cur_pos = (pos + CUR_NSAMP - CUR_MAX_N) % CUR_NSAMP;
    n = CUR_MAX_N;
}
```

**历史结果: 该段 27~92 µs → 4 µs。**

### 5.3 位置环与速度环错相

原本位置环嵌在速度环的 if 里（必然同拍），改成两个独立节拍后：

**位置模式峰值 79~95 → 57 µs，后续再优化到 51~52 µs。**

### 5.4 `sens_vel_diff` 改为 debug 专用

`g_vel_raw` 只被调试遥测使用，正式版没有消费者，但它内部有一次浮点除法。

```c
#if APP_MODE_DEBUG
    g_vel_raw = sens_vel_diff(th14);
#endif
```

**峰值再降 4~5 µs。**

### 5.5 消除 32 位整数除法（定点化）

```c
// motor_set(): 电流环每拍调用一次（当前 10 kHz，约 100 µs）
p = duty * (ARR+1) / 1000;          →  (duty * (ARR+1) * 33) >> 15
// ctrl_step(): 当前 10 kHz，约 100 µs
mag = (q4 * 3300) / 65520;          →  (q4 * 3302) >> 16
```

RV32 无硬件除法，每次约 100~150 周期。**位置模式峰值再降 2~3 µs。**

### 5.6 移除正式版里的调试代码

`PROF_DT` 统计块、`g_dbg_isr++` / `g_pos_cnt++` / `g_vel_cnt++` / `g_pll_cnt++`
全部加 `#if APP_MODE_DEBUG`。**实测无可见收益（约 0.2 µs），属顺手清理。**

---

## 6. 已证伪并回退的尝试（供后人参考）

### 6.1 PWM 改为边沿对齐

**动机:** 中断次数从 40 kHz 减半到 20 kHz，省掉一半"空转"的中断进出。

**结果: ISR 分布与中心对齐几乎相同（51~58 vs 51~59 µs），但抖动明显变差。**

**原因:** 被省掉的那半拍只做一次 `s_ctrl_div ^= 1` 自增，本来就几乎免费。

**⚠️ 重要: 切换 PWM 对齐方式时必须同步改 `ENC_TICK_DIV`**

```
中心对齐（中断 40 kHz）: ENC_TICK_DIV = 10  → 4 kHz
边沿对齐（中断 20 kHz）: ENC_TICK_DIV = 5   → 4 kHz
```

**漏改会导致所有环路频率减半，严重抖动。本项目因此错过一次。**

### 6.2 位置环移出编码器拍（相位错开 1 或 3 拍）

虽然能把 `ISR>100µs` 次数从 15252 降到 554（27 倍），但**位置环反馈变旧 25~75 µs，
外环相位滞后增加，导致严重抖动。**

**结论: 位置环必须与编码器读同拍。可以错开的只是"位置环 vs 速度环"（见 5.3）。**

### 6.3 速度环降速到 500 Hz

**不改变单次执行耗时，峰值不变**，而且把位置环连带降到 250 Hz。已回退。

### 6.4 `traj_step` 的 `sqrtf` 改牛顿迭代

**实测对 ISR 无影响**（轨迹计算不是热点），但改动数学等价、无害，保留。

### 6.5 增大接收 DMA 环（512 → 1024）

**实测接收环最大占用仅 3%，从未接近溢出** → 不是丢包原因。改动无害，保留。

---

## 7. 电流环降至 10 kHz（已实施）

本节原为剩余缺口与下一步方案；2026-12-18 已在 `e1b7ac7` 实施，随后
`2eb7a3e` 扩大电流平均窗口、`ff9d06c` 完成慢衰减 + 10 kHz 堵转复调。

20 kHz 版本中，峰值为 51~59 µs，距 50 µs 预算还差 1~9 µs，发生在编码器拍：

```
电流 20 + 编码器 SPI 9 + PLL 7 + 速度环 17 = 53 µs
```

### 7.1 已排除

| 项 | 原因 |
|---|---|
| 编码器 SPI 改 DMA | 每次读都要重新使能，DMA 化复杂且只能省 3.5 µs（协议开销省不掉） |
| 提高 SPI 时钟到 18 MHz | 未验证编码器是否支持，风险大 |
| 速度环/PLL 定点化 | 工作量大，需重写并重调 PID |

### 7.2 实施内容: 电流环降到 10 kHz

**依据:** 改造时电流环 PI 的零点 = Ki/Kp = 150/2 = 75 rad/s ≈ 12 Hz
（最终复调把 Ki 调到 600 后，零点约为 300 rad/s ≈ 48 Hz，仍远低于 Nyquist 5 kHz），
闭环带宽受限于采样率与电机电气时间常数（L/R，典型 40~100 µs → 1.6~4 kHz），
**实际带宽约 1~2 kHz，10 kHz 采样（Nyquist 5 kHz）完全够用。**

**实现:** 保持 PWM 20 kHz（纹波不变），只把电流环执行率降到 10 kHz：

```c
// 改造前: 40k/2 = 20 kHz
s_ctrl_div ^= 1u;
if(s_ctrl_div == 0u) { ...电流环... }

// 改造后: 40k/4 = 10 kHz（实际取 ==1 的奇数次拍，避开编码器的偶数拍）
s_ctrl_div = (uint8_t)((s_ctrl_div + 1u) & 3u);
if(s_ctrl_div == 1u) { ...电流环... }
```

**已同步修改:**

1. `CTRL_DT_S`（电流环的 DT）: 50 µs → 100 µs
2. `s_ki`: **不能因为 DT 改变就把 Ki 减半**（积分项本身含 `CTRL_DT_S`）。后续在慢衰减+10kHz 堵转条件下复调，定稿值为 **600**。
3. 验证电流环阶跃响应与稳定性

**设计收益:**

| 项 | 改造前 | 改造后 |
|---|---|---|
| 电流环 CPU 占用 | 18 µs × 20k = 36% | 18 µs × 10k = 18% |
| ISR 峰值频率 | 每 2 次 update 执行一次电流环 | 每 4 次 update 执行一次 → >50 µs 事件减半 |
| 电流平均窗口 | 50 µs（1 个 PWM 周期） | 100 µs（2 个周期，更平滑） |

**落地结果（2026-12-18）:**

- 电流环参数定为 `Kp=2`、`Ki=600`、`α=0.04`、积分限幅 `1.0`
- 慢衰减 + 舵机堵转（6 V）复调：目标 50/100/200/300 mA 的滤波电流
  10~90% 上升时间约为 11.6/8.6/7.1/5.4 ms，稳态误差 <1 mA，峰值过冲约 6~11%
- `Kp=3/4`、`Ki=800` 的原始电流尖峰更大，未采用
- 编码器/速度环/位置环节拍保持不变；10 kHz 版本的完整 ISR 分布尚未重新测量

---

## 8. 相关的其他实测结论

### 8.1 Flash 保存期间的 DXL 应答（已解决）

旧实现写 EEPROM 参数 200 ms 后整条记录一次性编程，标准字编程每个字约 5 ms，
19 个字合计约 **95 ms** CPU 停转；即使只追加、不擦页，这 95 ms 仍会让
上位机读回或下一条指令报 TIME OUT。

当前实现（单页多槽追加日志）在 `dxl_cfg_write_record()` 里每写一个 32 位字
就调用一次 `dxl_poll()` / `dxl_tx_poll()`，正常追加保存期间 DXL 应答可穿插
进行。实测追加保存期间 PING 最大响应约 **10 ms**，页满整页擦除那次约
**17 ms**；测试 W 包含回归检查。

### 8.2 写 Goal Position 的应答应优先发出

原来控制运算（`ctrl_pos_goto`/`ctrl_pos_set_ref`）在收帧处理里同步执行，
应答要等它做完才入队 → 写操作长尾延迟达 26 ms。

**改成"收帧只记录待办，主循环在 `dxl_tx_poll()` 之后执行" → 长尾降到 11 ms。**

### 8.3 速度环增益来自控制表，不是源码默认值

```c
s_vkp = Velocity P(78) * 0.01;
s_vki = Velocity I(76) * 0.01;
```

**调速度环增益必须写寄存器 76/78；修改源码里的初始值无效。**

位置环同理: `s_pkp = Pos P(84) * 0.01`、`s_pki = Pos I(82) * 0.01`、`s_pkd = Pos D(80) * 0.01`。

**出厂默认:**

| 寄存器 | 值 | 内部增益 |
|---|---|---|
| Velocity P (78) | 3000 | Kp = 30 |
| Velocity I (76) | 600 | Ki = 6 |
| Position P (84) | 800 | Kp = 8 |
| Position I (82) | 200 | Ki = 2 |
| Position D (80) | 50 | Kd = 0.5 |

### 8.4 速度标度: PLL 必须用真实采样间隔

用固定 `PLL_DT = 1/4000` 折算时，实测报告速度比位置差分**高 4.7%**，
速度环因此把实际转速压低同样比例 → 稳态误差。

```c
uint32_t now_us = (uint32_t)(TIM4->CNT);
float dt = (float)(uint32_t)(now_us - s_enc_last_us) * 1.0e-6f;
s_enc_last_us = now_us;
if(dt <= 0.0f || dt > 0.05f) { dt = 2.5e-4f; }
g_vel_pll = sens_pll_step_dt(th14, dt);
```

修复后标度比值 1.047 → 0.996 ✓

---

## 9. 复现测量所需的代码片段

```c
/* ---- ctrl.c 或 ch32v20x_it.c ---- */
extern volatile uint8_t  g_trace_buf[];
extern volatile uint16_t g_trace_len;
volatile uint8_t  g_trace_buf[2048];
volatile uint16_t g_trace_len = 0u;

/* ---- TIM3 ISR 入口 ---- */
uint32_t _t0 = (uint32_t)(TIM4->CNT);

/* ---- TIM3 ISR 出口（最外层大括号之前） ---- */
{ uint16_t d = (uint16_t)((uint32_t)(TIM4->CNT) - _t0);
  static uint8_t skip = 0u;
  if(++skip >= 8u) { skip = 0u;
    if(g_trace_len < 2047u)
        g_trace_buf[g_trace_len++] = (uint8_t)(d > 255u ? 255u : d); } }

/* ---- main.c: USART2 初始化 (PA2, 115200, 仅 TX) ---- */
static void dbg2_init(void)
{
    GPIO_InitTypeDef gpio; USART_InitTypeDef uart;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);
    gpio.GPIO_Pin = GPIO_Pin_2; gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP; GPIO_Init(GPIOA, &gpio);
    uart.USART_BaudRate = 115200; uart.USART_WordLength = USART_WordLength_8b;
    uart.USART_StopBits = USART_StopBits_1; uart.USART_Parity = USART_Parity_No;
    uart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    uart.USART_Mode = USART_Mode_Tx; USART_Init(USART2, &uart);
    USART_Cmd(USART2, ENABLE);
}

/* ---- main.c: 主循环里慢速 dump ---- */
static void dbg2_poll(void)
{
    static uint16_t sent = 0u;
    if(g_trace_len == 0u) { return; }
    if(sent < g_trace_len) {
        if(USART_GetFlagStatus(USART2, USART_FLAG_TXE) != RESET)
        { USART_SendData(USART2, g_trace_buf[sent++]); }
    } else { sent = 0u; g_trace_len = 0u; }
}
```

**PC 侧读取:** `/dev/ttyACM1`（WCH-Link CDC），115200，读 2048 字节后统计分位数。

---

## 10. 变更历史

| 提交 | 内容 |
|---|---|
| `881ec31` | 定稿基线: `8794cb2` + 电流平均限 16 样本 |
| `3dad29e` | 主频 96 → 144 MHz（全部外设适配） |
| `194c911` | 位置环与速度环错相运行 |
| `022600f` | `sens_vel_diff` 改 debug 专用 + 统计计数器条件编译 |
| `036be09` | 消除两处 32 位整数除法（定点化） |
| `995cffe` | 清理 ISR 诊断代码，定稿 |
| `8d4d278` | 速度环: 换向清零改给定符号 + PLL 真实间隔 + 非位置模式清死区标志 |
| `e1b7ac7` | 电流环 20 kHz → 10 kHz，相位避开编码器拍 |
| `2eb7a3e` | 电流平均窗口覆盖完整 100 µs，`CUR_MAX_N` 16 → 56 |
| `8dc4e55` | 修复 10 kHz 电流环的 Ki 误减半 |
| `ff9d06c` | 电流积分限幅默认 1.0；慢衰减 + 10 kHz 堵转复调定稿（Ki=600, α=0.04） |
