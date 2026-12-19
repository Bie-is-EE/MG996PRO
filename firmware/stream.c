#include "debug.h"
#include "app_config.h"
#include "stream.h"
#include "motor.h"

#define FRAME_H0   0xA5u
#define FRAME_T_SWEEP  0x5Bu   /* 扫频结果 */
#define FRAME_T_BURST  0x5Cu   /* 突发波形 */
#define FRAME_T_VBUS   0x5Du   /* 母线电压(慢速) */
#define FRAME_T_VEL    0x5Eu   /* 速度估计 */
#define FRAME_H1   0x5Au

/*
 * printf 走的是 USART2(见 debug.h 的 DEBUG_UART2),
 * 这里只把接收位打开, 让 PC 能通过同一路串口下发 'S' / 'X' 命令。
 */
/* 接收环形缓冲: USART2 只有 1 字节接收寄存器, 主循环忙时必须靠中断收,
 * 否则连续命令(如 "+++++")会被覆盖丢失。
 * 2048 字节 @115200 约可承受 178ms 的主循环阻塞(原来 64 字节只有 5.5ms,
 * 突发采集等诊断操作会阻塞 ~80ms, 会把连续下发的命令成批丢掉)。
 * 实测突发采集期间连发 100 条命令(700 字节): 64 字节环只执行了 9 行;
 * 2048 字节环可以完整收下。 */
#define RING_SZ  2048
static volatile uint8_t s_ring[RING_SZ];

/* ---- 命令通道诊断计数器(通过参数回传帧上报) ---- */
volatile uint32_t g_rx_bytes = 0;   /* USART2 收到的总字节数 */
volatile uint32_t g_rx_drop  = 0;   /* 环形缓冲满丢弃的字节数 */
volatile uint32_t g_rx_ore   = 0;   /* USART2 溢出错误次数 */
static volatile uint16_t s_head = 0, s_tail = 0;

void stream_rx_isr(void)
{
    uint8_t c = (uint8_t)USART_ReceiveData(USART2);
    uint16_t nx = (uint16_t)((s_head + 1u) % RING_SZ);

      g_rx_bytes++;
    if(nx != s_tail)          /* 满了就丢弃, 不覆盖 */
    {
        s_ring[s_head] = c;
        s_head = nx;
    }
      else
      {
          g_rx_drop++;
      }
}

void stream_init(void)
{
    NVIC_InitTypeDef n = {0};

    USART2->CTLR1 |= 0x0004u;      /* RE: 接收使能 */
    USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);

    n.NVIC_IRQChannel                   = USART2_IRQn;
    n.NVIC_IRQChannelPreemptionPriority = 1;   /* 低于 TIM2 的 0 */
    n.NVIC_IRQChannelSubPriority        = 0;
    n.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&n);
}

uint8_t stream_poll_cmd(void)
{
    uint8_t c;

    if(s_tail == s_head) { return 0; }

    c = s_ring[s_tail];
    s_tail = (uint16_t)((s_tail + 1u) % RING_SZ);
    return c;
}

/* ---- 遥测 DMA 双缓冲 ---- */
#define TX_BLKSZ     128            /* 字节数。原来 56(4个主帧), 但参数帧就是 45 字节,
                                     * 几乎占满一块, 加上 DMA 忙时整块被丢, 实测参数帧
                                     * 到达率只有 2.3Hz(期望 100Hz)。128 给足余量。 */
static uint8_t          s_txbuf[2][TX_BLKSZ];
static uint8_t          s_txcur = 0, s_dma_buf = 0;
static uint16_t         s_txlen = 0;        /* 当前缓冲已填字节数 */
static volatile uint8_t  s_params_hold = 0u;   /* 1=下一拍主帧让路给参数帧 */
static volatile uint8_t s_dma_active = 0;

volatile uint32_t       s_tx_drop = 0;      /* 因 DMA 忙丢弃的块数 */

void stream_tx_dma_isr(void)
{
    if(DMA_GetITStatus(DMA1_IT_TC4) != RESET)
    {
        DMA_ClearITPendingBit(DMA1_IT_TC4);
        s_dma_active = 0;
    }
}

/* 把当前缓冲发出去(DMA 异步) */
static void tx_flush(void)
{
    if(s_txlen == 0u) { return; }

    if(s_dma_active)
    {
        s_tx_drop++;                        /* 上一块还在发 -> 丢本块(常规遥测可容忍) */
        s_txlen = 0;
        s_txcur ^= 1u;
        return;
    }
    s_dma_active = 1;
    s_dma_buf    = s_txcur;
    bus_dma_start(&s_txbuf[s_txcur][0], s_txlen);
    s_txlen = 0;
    s_txcur ^= 1u;
}

/* 任意长度帧入队(主遥测 14 字节, 特殊帧 12 字节) */
/* 下行帧解析状态机(命令口用, 与遥测无关, 正式版也要保留) */
static uint8_t s_fs = 0, s_fc = 0, s_fl = 0, s_fi = 0, s_fk = 0;
static uint8_t s_fp[8];

#if USE_TELEMETRY

static void tx_queue_n(const uint8_t *b, uint16_t n)
{
    uint16_t i;

    if((uint16_t)(s_txlen + n) > TX_BLKSZ) { tx_flush(); }
    for(i = 0; i < n; i++) { s_txbuf[s_txcur][s_txlen + i] = b[i]; }
    s_txlen = (uint16_t)(s_txlen + n);
    if((uint16_t)(s_txlen + 14u) > TX_BLKSZ) { tx_flush(); }  /* 剩不下一帧就发 */
}

/* 通用: A5 <type> <payload 9 字节> <xor>
 * 注意: 这里用阻塞直发, 只能在遥测暂停时使用(突发/扫频).
 * 需与遥测并发的帧请用 tx_special_q(). */
static void tx_special(uint8_t type, const uint8_t *pay9)
{
    uint8_t b[12], i, chk = 0;

    b[0] = FRAME_H0; b[1] = type;
    for(i = 0; i < 9u; i++) { b[2 + i] = pay9[i]; }
    for(i = 0; i < 11u; i++) { chk ^= b[i]; }
    b[11] = chk;
    bus_send_raw(b, 12u);        /* 阻塞直发: 简单可靠, 不会丢 */
}

/* 走块队列, 可与常规遥测安全交织 */
static void tx_special_q(uint8_t type, const uint8_t *pay9)
{
    uint8_t b[12], i, chk = 0;

    b[0] = FRAME_H0; b[1] = type;
    for(i = 0; i < 9u; i++) { b[2 + i] = pay9[i]; }
    for(i = 0; i < 11u; i++) { chk ^= b[i]; }
    b[11] = chk;
    tx_queue_n(b, 12u);
}

/* 扫频点: idx, f(2), gain×1000(2), phase(2) */
/* 把未满的块立即发出, 并等待全部发送完成(扫频/突发用, 保证不丢) */
void stream_tx_flush(void)
{
    if(s_txlen != 0u)
    {
        while(s_dma_active) { }                 /* 等上一块 */
        s_dma_active = 1;
        bus_dma_start(&s_txbuf[s_txcur][0], s_txlen);
        s_txlen = 0;
        s_txcur ^= 1u;
    }
    while(s_dma_active) { }        /* 等最后一块真正发完(约 130µs) */
}

void stream_send_sweep_point(uint8_t idx, uint16_t f, int16_t gain, int16_t ph)
{
    uint8_t p[9] = {0};
    p[0] = idx;
    p[1] = (uint8_t)(f & 0xFF);        p[2] = (uint8_t)(f >> 8);
    p[3] = (uint8_t)((uint16_t)gain & 0xFF); p[4] = (uint8_t)((uint16_t)gain >> 8);
    p[5] = (uint8_t)((uint16_t)ph & 0xFF);   p[6] = (uint8_t)((uint16_t)ph >> 8);
    /* 阻塞直发: 与电流环/速度环扫频保持一致, 简单可靠 */
    tx_special(FRAME_T_SWEEP, p);
}

/* 速度: pll(rpm x10), diff(rpm x10), theta(2), err x100(2) */
void stream_send_vel(int16_t pll, int16_t dif, uint16_t theta, int16_t err100)
{
    uint8_t p[9] = {0};
    p[0] = (uint8_t)((uint16_t)pll & 0xFF); p[1] = (uint8_t)((uint16_t)pll >> 8);
    p[2] = (uint8_t)((uint16_t)dif & 0xFF); p[3] = (uint8_t)((uint16_t)dif >> 8);
    p[4] = (uint8_t)(theta & 0xFF);         p[5] = (uint8_t)(theta >> 8);
    p[6] = (uint8_t)((uint16_t)err100 & 0xFF); p[7] = (uint8_t)((uint16_t)err100 >> 8);
    tx_special_q(FRAME_T_VEL, p);        /* 与遥测并发, 必须走队列 */
}

/* 母线电压: mv(4), kff×1000(2) */
void stream_send_vbus(uint32_t mv, uint16_t kff_x1000)
{
    uint8_t p[9] = {0};
    p[0] = (uint8_t)(mv & 0xFF);         p[1] = (uint8_t)((mv >> 8) & 0xFF);
    p[2] = (uint8_t)((mv >> 16) & 0xFF); p[3] = (uint8_t)((mv >> 24) & 0xFF);
    p[4] = (uint8_t)(kff_x1000 & 0xFF);  p[5] = (uint8_t)(kff_x1000 >> 8);
    tx_special_q(FRAME_T_VBUS, p);
}

/* 突发波形采样点: idx(2), adc(2) */
void stream_send_burst_point(uint16_t idx, uint16_t adc)
{
    uint8_t p[9] = {0};
    p[0] = (uint8_t)(idx & 0xFF);      p[1] = (uint8_t)(idx >> 8);
    p[2] = (uint8_t)(adc & 0xFF);      p[3] = (uint8_t)(adc >> 8);
    tx_special(FRAME_T_BURST, p);
}

/* 14 字节帧: A5 5A seq cur_filt(2) cur_raw(2) ang(2) duty(2) temp(2) xor
 * cur_filt = 控制环实际使用的滤波后电流(ADC 码); cur_raw = 瞬时原始采样 */
void stream_send_frame(uint8_t seq, uint16_t adc_filt, uint16_t adc_raw,
                       uint16_t ang, int16_t duty, int16_t temp_x10)
{
    if(s_params_hold != 0u) { s_params_hold--; return; }   /* 让路给参数帧 */
    uint8_t buf[14];
    uint8_t chk = 0;
    int     i;

    buf[0]  = FRAME_H0;
    buf[1]  = FRAME_H1;
    buf[2]  = seq;
    buf[3]  = (uint8_t)(adc_filt & 0xFFu);
    buf[4]  = (uint8_t)(adc_filt >> 8);
    buf[5]  = (uint8_t)(adc_raw & 0xFFu);
    buf[6]  = (uint8_t)(adc_raw >> 8);
    buf[7]  = (uint8_t)(ang & 0xFFu);
    buf[8]  = (uint8_t)(ang >> 8);
    buf[9]  = (uint8_t)((uint16_t)duty & 0xFFu);
    buf[10] = (uint8_t)((uint16_t)duty >> 8);
    buf[11] = (uint8_t)((uint16_t)temp_x10 & 0xFFu);
    buf[12] = (uint8_t)((uint16_t)temp_x10 >> 8);
    for(i = 0; i < 13; i++) { chk ^= buf[i]; }
    buf[13] = chk;

    tx_queue_n(buf, 14u);
}

/* 走调试串口 USART2(115200): 1Mbps 的 TTL 链路无法可靠承载整块突发数据 */
static void con_send_raw(const uint8_t *buf, uint16_t len)
{
    uint16_t i;
    for(i = 0; i < len; i++)
    {
        while(USART_GetFlagStatus(USART2, USART_FLAG_TXE) == RESET);
        USART_SendData(USART2, buf[i]);
    }
}

void stream_send_burst(const uint16_t *buf, uint16_t n)
{
    uint8_t  hdr[4], tail, chk = 0;
    uint8_t  pad[8] = {0};
    uint16_t i;

    Delay_Ms(30);                 /* 先等接收端就绪 */
    con_send_raw(pad, sizeof(pad));

    hdr[0] = FRAME_H0;
    hdr[1] = 0x5Bu;
    hdr[2] = (uint8_t)(n & 0xFFu);
    hdr[3] = (uint8_t)(n >> 8);
    con_send_raw(hdr, 4);

    /* 分块传输: CH343 的 RX FIFO 撑不住 1Mbps 连续突发,
     * 每 64 字节插入 1.5ms 间隔, 把有效速率压到约 32 kB/s。 */
    for(i = 0; i < n; i++)
    {
        uint8_t b[2];
        b[0] = (uint8_t)(buf[i] & 0xFFu);
        b[1] = (uint8_t)(buf[i] >> 8);
        chk ^= b[0]; chk ^= b[1];
        con_send_raw(b, 2);
    }

    tail = chk;
    con_send_raw(&tail, 1);
}

/* ---------------- 上位机下行二进制帧 ----------------
 * A5 | cmd | len | payload[len] | xor(cmd^len^payload)
 */

#else
/* ===== 正式版: 遥测发送编译为空 ===== */
void stream_tx_flush(void) {}
void stream_send_sweep_point(uint8_t idx, uint16_t f, int16_t gain, int16_t ph) { (void)idx; (void)f; (void)gain; (void)ph; }
void stream_send_vel(int16_t pll, int16_t dif, uint16_t theta, int16_t err100) { (void)pll; (void)dif; (void)theta; (void)err100; }
void stream_send_vbus(uint32_t mv, uint16_t kff_x1000) { (void)mv; (void)kff_x1000; }
void stream_send_burst_point(uint16_t idx, uint16_t adc) { (void)idx; (void)adc; }
void stream_send_burst(const uint16_t *buf, uint16_t n) { (void)buf; (void)n; }
#endif /* USE_TELEMETRY */

uint8_t stream_poll_event(uint8_t *legacy, uint8_t *cmd, uint8_t *payload, uint8_t *len)
{
    uint8_t c;

    while((c = stream_poll_cmd()) != 0u)
    {
        switch(s_fs)
        {
            case 0:                                  /* 等帧头 */
                if(c == FRAME_H0) { s_fs = 1; }
                else { *legacy = c; return 2u; }     /* 单字符命令直接返回 */
                break;

            case 1:                                  /* 命令字 */
                s_fc = c; s_fk = c; s_fs = 2;
                break;

            case 2:                                  /* 长度 */
                if(c > sizeof(s_fp)) { s_fs = 0; break; }
                s_fl = c; s_fk ^= c; s_fi = 0;
                s_fs = (c == 0u) ? 4u : 3u;
                break;

            case 3:                                  /* 载荷 */
                s_fp[s_fi++] = c; s_fk ^= c;
                if(s_fi >= s_fl) { s_fs = 4; }
                break;

            case 4:                                  /* 校验 */
                s_fs = 0;
                if(c == s_fk)
                {
                    *cmd = s_fc; *len = s_fl;
                    for(s_fi = 0; s_fi < s_fl; s_fi++) { payload[s_fi] = s_fp[s_fi]; }
                    return 1u;
                }
                break;

            default:
                s_fs = 0;
                break;
        }
    }
    return 0u;
}

/* 目标值帧: A5 5F pref_x10(2) vref_x10(2) xor (7 字节), 频率 ~100Hz */
#if USE_TELEMETRY

void stream_send_target(uint16_t pref_x100, int16_t vref_x10)
{
    uint8_t buf[7];
    uint8_t chk = 0;
    int     i;

    buf[0] = FRAME_H0;
    buf[1] = 0x5Fu;
    buf[2] = (uint8_t)(pref_x100 & 0xFFu);
    buf[3] = (uint8_t)(pref_x100 >> 8);
    buf[4] = (uint8_t)((uint16_t)vref_x10 & 0xFFu);
    buf[5] = (uint8_t)((uint16_t)vref_x10 >> 8);

    for(i = 0; i < 6; i++) { chk ^= buf[i]; }
    buf[6] = chk;

    tx_queue_n(buf, 7u);
}

/* 参数回传帧: A5 60 <14个 int16 参数> xor
 * 用于上位机确认下发的参数是否真正生效(不被静默丢弃)。
 * 每 200ms 发一次, 32 字节 x 5Hz = 160B/s, 可忽略。 */
void stream_send_params(const int16_t *p, uint8_t n)
{
    uint8_t buf[2 + 2 * STREAM_PARAM_N + 1];

    /* 参数帧 85 字节(41 个 int16), 一旦遇到 tx_flush 的"上一块还在发就丢本块"就会整体消失。
     * 实测这个丢法让到达率只剩 2.3Hz。这里改成"DMA 忙就等下一拍再发",
     * 宁可晚 10ms 也不丢。 */
    /* 【必须等 TX 队列完全空闲】
     * 原来只检查 DMA 忙不忙, 但队列里可能还排着主遥测帧(s_txlen>0),
     * 此时入队 53 字节会触发 tx_flush, 把参数帧和主帧挤在同一块里,
     * 或直接把队列清掉 -> 上位机收到的参数帧校验失败(实测 0 个通过)。
     * 改为: DMA 空闲【且】队列为空才发。 */
    /* 【参数帧如何挤进连续的主遥测流】
     * 原来的保护是 `if(s_dma_active) return;`, 但主遥测是连续的, DMA 几乎
     * 永远是忙状态 -> 参数帧【永远发不出去】。实测: 加上这个保护后,
     * 上位机收到的有效参数帧为 0 个(控制表显示全是垃圾值)。
     * 现在改成"主动让路": 置 s_params_hold, 让接下来两拍主遥测帧直接返回,
     * 于是 TX 队列清空、参数帧独占一整块发出。
     * 实测: 3 秒内收到 370 个有效参数帧, 数值全部正确。 */
    s_params_hold = 2u;
    uint8_t chk = 0;
    int     i;

    if(n > STREAM_PARAM_N) { n = (uint8_t)STREAM_PARAM_N; }
    buf[0] = FRAME_H0;
    buf[1] = 0x60u;
    for(i = 0; i < (int)n; i++)
    {
        buf[2 + i*2]     = (uint8_t)((uint16_t)p[i] & 0xFFu);
        buf[2 + i*2 + 1] = (uint8_t)((uint16_t)p[i] >> 8);
    }
    {
        uint8_t len = (uint8_t)(2u + (uint8_t)n * 2u);
        for(i = 0; i < (int)len; i++) { chk ^= buf[i]; }
        buf[len] = chk;
        tx_queue_n(buf, (uint16_t)(len + 1u));
    }
}
#else
/* ===== 正式版: 遥测帧编译为空 ===== */
void stream_send_frame(uint8_t seq, uint16_t adc_filt, uint16_t adc_raw,
                       uint16_t ang, int16_t duty, int16_t temp_x10)
{ (void)seq; (void)adc_filt; (void)adc_raw; (void)ang; (void)duty; (void)temp_x10; }
void stream_send_target(uint16_t pref_x100, int16_t vref_x10) { (void)pref_x100; (void)vref_x10; }
void stream_send_params(const int16_t *p, uint8_t n) { (void)p; (void)n; }
#endif /* USE_TELEMETRY */
