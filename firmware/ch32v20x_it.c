/********************************** (C) COPYRIGHT *******************************
 * File Name          : ch32v20x_it.c
 * Author             : WCH
 * Version            : V1.0.0
 * Date               : 2023/12/29
 * Description        : Main Interrupt Service Routines.
*********************************************************************************
* Copyright (c) 2021 Nanjing Qinheng Microelectronics Co., Ltd.
* Attention: This software (modified or not) and binary are used for 
* microcontroller manufactured by Nanjing Qinheng Microelectronics.
*******************************************************************************/
#include "ch32v20x_it.h"
#include "motor.h"
#include "debug.h"
#include "stream.h"
#include "ctrl.h"
#include "sensor.h"
#include "mg_cal.h"

void NMI_Handler(void) __attribute__((interrupt()));
void HardFault_Handler(void) __attribute__((interrupt()));
void TIM2_IRQHandler(void) __attribute__((interrupt()));
void USART2_IRQHandler(void) __attribute__((interrupt()));
void DMA1_Channel1_IRQHandler(void) __attribute__((interrupt()));
void DMA1_Channel4_IRQHandler(void) __attribute__((interrupt()));
void TIM3_IRQHandler(void) __attribute__((interrupt()));
void DMA1_Channel2_IRQHandler(void) __attribute__((interrupt()));
void USART1_IRQHandler(void) __attribute__((interrupt()));

/* 在 main.c 中定义 */
extern volatile uint32_t g_tim2_ticks;
volatile uint16_t        g_ms_ticks = 0u;     /* 1ms 计数(16 位, 干净回绕) */
static   uint8_t         g_ms_div   = 0u;     /* TIM2 20kHz -> 1kHz (注意不是 TIM3!) */

volatile uint32_t g_enc_good = 0;   /* 编码器 CRC 成功次数 */

/* 多圈累计: 14 位编码器本身只有 0~16383(单圈), 这里按相邻采样差累加,
 * 得到可正可负的连续计数。DXL 位置 = g_enc_multi / 4 (16384/4096 = 4)。
 * 采样 4kHz, 相邻两拍之间不可能转过半圈, 所以 (int16_t) 差值是安全的。 */
volatile int32_t  g_enc_multi = 0;
volatile uint16_t g_enc_th14  = 0;   /* 最近一次 14 位单圈角度 */
volatile uint16_t g_enc_raw_th14 = 0; /* DriveMode 反转前的原始 14 位角度(诊断用) */
volatile uint32_t g_enc_bad  = 0;   /* 编码器 CRC 失败次数 */

/*********************************************************************
 * @fn      NMI_Handler
 *
 * @brief   This function handles NMI exception.
 *
 * @return  none
 */
void NMI_Handler(void)
{
  while (1)
  {
  }
}

/*********************************************************************
 * @fn      HardFault_Handler
 *
 * @brief   This function handles Hard Fault exception.
 *
 * @return  none
 */
void HardFault_Handler(void)
{
  NVIC_SystemReset();
  while (1)
  {
  }
}

/*********************************************************************
 * @fn      TIM2_IRQHandler
 *
 * @brief   TIM2 更新中断, 20kHz(由 g_tele_rate 决定, 默认 20000Hz)。
 *
 * @note    本项目关闭了硬件压栈(HPE)：startup 写入 INTSYSCR=0x1，
 *          所有中断使用标准 `interrupt()` 属性，由编译器保存/恢复寄存器。
 *          不要把 INTSYSCR 改回 0x3，也不要把处理函数改成 naked/HPE 属性。
 *          每 500 次(20kHz 下 = 25ms)翻转一次 PA1, 用示波器/LED 即可确认中断在跑。
 *
 *          注意: main.c 里的变量 ms 不是毫秒, 它就是这个中断的 tick 计数,
 *          频率 = g_tele_rate(默认 20kHz, 即 50us/tick)。
 *          所以 ms % 40 = 500Hz, ms % 500 = 40Hz。
 */
void TIM2_IRQHandler(void)
{
    if(TIM_GetITStatus(TIM2, TIM_IT_Update) != RESET)
    {
        TIM_ClearITPendingBit(TIM2, TIM_IT_Update);

        g_tim2_ticks++;


        /* 毫秒计数单独维护成 16 位。
         * 不要用 (uint16_t)(g_tim2_ticks/20): 32 位计数每 2.5 天溢出一次,
         * 而"除以 20"和"截断成 16 位"两个边界不对齐, 溢出瞬间会跳
         * (0 - 52427) mod 65536 = 13109 ms ≈ 13 秒, 看门狗/超时会误判。
         * 这里每 20 个 tick 让 16 位变量自增 1, 回绕是完全规整的模运算,
         * 所有 (now - last) 的差值都天然正确。 */
        /* 【分频基数 = 20, 因为这里的时基是 TIM2 的 20kHz 中断】
         * 注意: 这段代码在 TIM2_IRQHandler 里, 不在 TIM3 里!
         *   TIM3(中心对齐, ARR 3599) -> ISR 40kHz  (实测 39923Hz, 每周期两次 update)
         *   TIM2(ARR = SystemCoreClock/20000)   -> ISR 20kHz
         * g_ms_ticks 的时基是 TIM2 的 20kHz -> /20 = 1kHz ✓
         * (曾经把 TIM2 的 ARR 写死成 96000000u, 144MHz 下变成 30kHz,
         *  于是 Realtime Tick 快 1.5 倍; 改用 SystemCoreClock 后恢复。) */
        if(++g_ms_div >= 20u) { g_ms_div = 0u; g_ms_ticks++; }
        /* 原来这里每 500 tick 翻转一次 PA1 当"示波器心跳", 但 PA1 是
         * 母线电压采样输入(ADC2_IN1) —— 纯属死代码且是个隐患, 已删除。
         * 需要确认中断在跑的话, 看 g_tim2_ticks 或 PA8 的 LED 心跳。 */
    }
}



/* USART2 接收中断: 命令进环形缓冲, 避免主循环忙时丢命令 */
void USART2_IRQHandler(void)
{
    uint16_t sr  = USART2->STATR;
    uint8_t  ore = (uint8_t)((sr & USART_FLAG_ORE) != RESET);

    if(ore) { g_rx_ore++; }        /* 硬件接收溢出: 有字节被丢弃 */

    if((sr & USART_FLAG_RXNE) != RESET)
    {
        stream_rx_isr();           /* 读 DATAR, 同时清 RXNE 和 ORE */
        USART_ClearITPendingBit(USART2, USART_IT_RXNE);
    }
    else if(ore)
    {
        (void)USART2->DATAR;       /* 只有 ORE: 读 DATAR 清标志, 防止接收卡死 */
    }
}

/* DMA1_CH1 传输完成: 20 kHz, 电流环在这里运行(采样完成后立即计算) */
/* DMA1_CH1 不再产生控制节拍(见 sens_cur_init), 保留空处理函数 */
void DMA1_Channel1_IRQHandler(void)
{
    if(DMA_GetITStatus(DMA1_IT_TC1) != RESET)
    {
        DMA_ClearITPendingBit(DMA1_IT_TC1);
    }
}

/* TIM3 更新中断: 中心对齐下每周期触发两次(峰值 + 谷底)
 *   每 4 次(10 kHz): 对 DMA 窗口中最近的采样点求平均, 再跑电流环 */
static volatile uint8_t s_ctrl_div = 0;
/* 1kHz 控制节拍(由 TIM3 更新中断分频产生)
 * TIM3 是中心对齐: 每个 PWM 周期(20kHz)产生【两次】update(下溢+上溢)
 * -> ISR = 40kHz (实测裸计数 39923Hz 验证)。
 * 所以要 40 分频才得到 1kHz —— 但下面这段是 TIM2 的 ISR, 见其注释。 */
#define ENC_TICK_DIV    10u   /* 40kHz/10 = 4kHz: 编码器+PLL */
#define CTRL_TICK_DIV   4u    /* 4kHz/4 = 1kHz: 速度环 */
volatile uint8_t g_ctrl_tick = 0;
static uint16_t  s_tick_div  = 0;
static uint16_t  s_enc_div   = 0;
static uint32_t s_enc_last_us = 0u;   /* 上次成功采样的 TIM4 时刻 */
static uint16_t  s_pos_div   = 5;   /* 初值 5: 与速度环(4 的倍数)错相 */

void TIM3_IRQHandler(void)
{
    if(TIM_GetITStatus(TIM3, TIM_IT_Update) != RESET)
    {
        TIM_ClearITPendingBit(TIM3, TIM_IT_Update);

        /* ---- 电流环: 每 4 次更新 = 10 kHz ----
         * 相位选第 1,5,9... 次 ISR(奇数次): 编码器拍固定在第 10,20...
         * 次(偶数), 速度/位置环又在编码器拍里, 所以电流拍不会和它们重叠.
         * 电流反馈来自 ADC 连续采样平均, 不依赖编码器角度, 错相不会像
         * 以前移动速度/位置环那样造成反馈变旧. */
        s_ctrl_div = (uint8_t)((s_ctrl_div + 1u) & 3u);
        if(s_ctrl_div == 1u)
        {
            sens_cur_avg_isr();
            sens_cur_hold();
            ctrl_step();
        }

        /* ---- 编码器 + PLL: 每 10 次更新(40kHz/10 = 4kHz) ----
         * 提高采样率的目的是压制编码器量化噪声: 4kHz 下每个速度窗口
         * 的量化误差是 1kHz 时的一半。SPI @12MHz 读 32 位约 2.7us,
         * 4kHz 下只占 1% CPU。 */
        if(++s_enc_div >= ENC_TICK_DIV)
        {
            uint32_t encv;
            s_enc_div = 0u;
            encv = sens_enc_read_raw();
            g_enc_cache = encv;
            if(sens_enc_crc_ok(encv))
            {
                uint16_t th14 = sens_enc_angle(encv);
                g_enc_raw_th14 = th14;
                /* 出厂校准：磁铁翻面时只反转传感器角度方向，不改电机输出。
                 * 必须在 DriveMode bit0 和 PLL/多圈累计之前应用。 */
                if(g_mg_enc_invert != 0u)
                {
                    th14 = (uint16_t)((16384u - th14) & 0x3FFFu);
                }
                /* Drive Mode bit0 = 方向反转: 在源头把 14 位角度取反
                 * (0<->16383 镜像), 后面 PLL/多圈累加/位置反馈全部自动跟随。 */
                {
                    extern volatile uint8_t g_drive_dir;
                    if(g_drive_dir != 0u) { th14 = (uint16_t)((16384u - th14) & 0x3FFFu); }
                }
                /* 【用真实经过时间做差分, 不用固定 PLL_DT】
                 * 实测(144MHz): 报告速度比位置差分高 4.7%, 导致速度环把实际
                 * 转速压低了同样的比例 -> 稳态误差 3.4~5.6%。
                 * 原因是 PLL 按固定 4kHz 折算, 而实际采样率与它不完全一致。
                 * 改用 TIM4(1MHz) 测量相邻两次成功采样的真实间隔。 */
                {
                    uint32_t now_us = (uint32_t)(TIM4->CNT);
                    float    dt     = (float)(uint32_t)(now_us - s_enc_last_us) * 1.0e-6f;
                    s_enc_last_us   = now_us;
                    if(dt <= 0.0f || dt > 0.05f) { dt = 2.5e-4f; }   /* 兜底: 4kHz */
                    g_vel_pll = sens_pll_step_dt(th14, dt);
                }
                /* 【sens_vel_diff 仅调试版需要】
                 * g_vel_raw 只用于调试遥测(main.c 的 stream_send_vel),
                 * 正式版没有任何消费者。它内部有一次浮点除法, 每 4kHz 执行。
                 * 用条件编译省掉, 可减少编码器拍的耗时(实测编码器拍峰值 ~62us,
                 * 其中这部分约 7us)。 */
#if APP_MODE_DEBUG
                g_vel_raw = sens_vel_diff(th14);
#endif
                g_vel_th  = th14;
                g_enc_ok  = 1u;
                g_enc_good++;

                /* 多圈累计: 相邻两拍求 14 位有符号增量后累加。
                 * 4kHz 下电机再快也不可能在两拍间转过半圈, 所以不会判错方向。
                 * 范围 ±1044479 圈位 x 4 = ±4177916, int32 足够。
                 *
                 * 【重要】这里原来用两个函数内静态变量(s_th14_prev / s_th14_init)
                 * 做"首拍初始化"判断。实测它们会在运行时被清掉 —— 初始化分支每拍
                 * 都执行, g_enc_multi 永远等于当前 14 位角度, 多圈功能完全失效
                 * (实测累加分支执行次数恒为 0, 位置读数在 4096 处环绕)。
                 * 改成不依赖任何静态: 用全局 g_enc_good(成功采样计数)判断首拍,
                 * 用已有的全局 g_enc_th14 保存上一拍角度。 */
                if(g_enc_good == 1u)                 /* 第一次成功采样 */
                {
                    g_enc_multi = (int32_t)th14;     /* 上电取绝对初值 */
                }
                else
                {
                    /* 【关键】相邻两拍求差后必须做"跨零点修正"。
                     * th14 是 0~16383 的单圈绝对角度, 电机转过编码器零点时
                     * 原始差会突然变成 ∓16000 左右(例如 16000->100 得到 -15900),
                     * 而真实运动只有 +484。以前直接把这个原始差累加进去,
                     * 结果电机每转一圈累加值就被打回 16384, g_enc_multi 永远
                     * 困在 0~16383 —— 表现成多圈功能完全失效(位置在 4096 环绕)。
                     * 4kHz 采样下两拍之间不可能转过半圈, 所以只要幅度超过半圈,
                     * 就一定是跨越了零点, 用 ±16384 修正即可。 */
                    {
                        int16_t raw = (int16_t)(th14 - g_enc_th14);
                        if(raw >  8192) { raw = (int16_t)(raw - 16384); }
                        if(raw < -8192) { raw = (int16_t)(raw + 16384); }
                        g_enc_multi += raw;
                    }
                    if(g_enc_multi >  4177916) { g_enc_multi =  4177916; }
                    if(g_enc_multi < -4177916) { g_enc_multi = -4177916; }
                }
                g_enc_th14 = th14;

                /* ---- 速度环: 每 4 个编码器节拍(4kHz/4 = 1kHz) ---- */
                if(++s_tick_div >= CTRL_TICK_DIV)
                {
                    s_tick_div = 0u;
                    g_ctrl_tick = 1u;
                    ctrl_vel_step(g_vel_pll);
                }

                /* ---- 位置环: 每 8 个编码器节拍(4kHz/8 = 500Hz), 与速度环【错相】----
                 * 位置环和速度环都跑在"编码器拍"上(反馈才新鲜), 但放在不同的
                 * 编码器拍, 从而把两者的耗时拆到两次中断:
                 *   速度环: 第 4、8、12... 个编码器样本
                 *   位置环: 第 5、13、21... 个   (初值 5, 避开 4 的倍数)
                 * 反馈角度年龄最多 1 个编码器周期(250us), 与同拍几乎无差别;
                 * 但单次 ISR 不再同时承担两个环, 峰值可从 65~81us 降到 ~48us。
                 * (与之前"把位置环移出编码器拍"不同 —— 那种做法反馈会变旧
                 *  25~75us, 实测导致严重抖动, 已废弃。) */
                if(++s_pos_div >= 8u)
                {
                    s_pos_div = 0u;
                    /* 位置环必须用"连续多圈角度", 不能用单圈角度:
                     * 单圈在 0/360 处回绕, 目标设 360° 时电机会一直转不停 */
                    /* 反馈量纲必须跟模式一致, 否则整圈误差会让电机一直转 */
                    {
                        extern volatile uint8_t g_dxl_ext_pos;
                        float th_deg = g_dxl_ext_pos
                                     ? (float)g_enc_multi * 360.0f / 16384.0f
                                     : (float)th14        * 360.0f / 16384.0f;
                        ctrl_pos_step(th_deg);
                    }
                }
            }
            else { g_enc_bad++; }
        }
    }
}

/* DMA1_CH4: USART1 TX 传输完成 */
void DMA1_Channel4_IRQHandler(void)
{
    stream_tx_dma_isr();
}

/* DMA1_CH2: SPI1 RX 完成 -> 编码器采样完成 */
void DMA1_Channel2_IRQHandler(void)
{
    sens_enc_dma_isr();
}


/*******************************************************************************
* Function Name  : USART1_IRQHandler
* Description    : TTL 总线接收中断(压测回环用)
*******************************************************************************/
/* C 侧中断处理；USART1_IRQHandler 使用标准 interrupt 属性负责上下文保存。 */
void bus_isr_c(void)
{
    uint16_t st = USART1->STATR;

    extern volatile uint32_t g_bt_isr, g_bt_idle, g_bt_ore;
    g_bt_isr++;

    if(st & 0x0010u)                       /* IDLE: 总线空闲, 处理 DMA 增量 */
    {
        g_bt_idle++;
        /* 关键: 先清 IDLE 标志(总线刚空闲, DATAR 应为空, 不会抢 DMA 字节),
         * 再排空 DMA. 顺序反了会偶发丢字节(实测 0.2% -> 2.5%). */
        (void)USART1->STATR;
        (void)USART1->DATAR;
        /* debug 版走 TTL 总线回环压测; release 版走 DXL 从站 */
#if !APP_MODE_DEBUG
        { extern void dxl_idle_drain(void); extern uint8_t dxl_active(void);
          if(dxl_active()) { dxl_idle_drain(); } else { bus_idle_drain(); } }
#else
        bus_idle_drain();
#endif
    }
    if(st & 0x0008u)                       /* ORE: 溢出 */
    {
        g_bt_ore++;
        (void)USART1->DATAR;
    }
}

/* 标准 interrupt 包装：编译器生成完整的寄存器保存/恢复序言与 mret。 */
void USART1_IRQHandler(void)
{
    bus_isr_c();
}

/* 把连续多圈累计重新基准化到当前的 14 位单圈角度。
 * 手册: Present Position(132) 在以下时刻会重置为"一圈内的绝对值":
 *   - 切换到 Position Control Mode(3) 时
 *   - 在 Position Control Mode 下使能扭矩时
 *   - 上电 / REBOOT 时
 * 对应的内部动作就是让连续位置基线与 th14 对齐, 这样
 *   Present Position = (enc_multi/4 - homing) mod 4096
 * 与实际一致, 且位置环仍可使用连续反馈(不产生回绕歧义)。 */
int32_t enc_rebase_multiturn(void)
{
    int32_t old = (int32_t)(g_enc_multi / 4);
    g_enc_multi = (int32_t)g_enc_th14;
    /* 返回"连续位置跳了多少个计数", 调用方必须把位置环的目标 s_pref
     * 也偏移同样的量, 否则"先设目标再使能"会因重基准而指向很远的地方
     * (实测: 电机多转一整圈, 行程 -4018 而不是 +90)。 */
    return (int32_t)(g_enc_multi / 4) - old;
}

/* 连续编码器位置(单位同 Present Position, 4096/圈), 不折回。 */
int32_t enc_continuous(void)
{
    return (int32_t)(g_enc_multi / 4);
}
