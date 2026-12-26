#include "debug.h"
#include "sensor.h"

#include <math.h>

/* ================== 温度电路参数(原理图 V0.1) ==================
 * SDNT1608X104F3950FTF: "104" = 10 x 10^4 = 100kΩ, B = 3950
 * ================================================================== */
#define TEMP_VREF_MV     3300.0f
#define TEMP_R_PULL      10000.0f     /* R3 10k 上拉 */
#define TEMP_R_PAR       100000.0f    /* R2 100k 与 NTC 并联 */
#define TEMP_NTC_R0      100000.0f    /* NTC 25°C 阻值 */
#define TEMP_NTC_B       3950.0f
#define TEMP_T0_K        298.15f

/* ================== 编码器引脚 ================== */
#define ENC_PORT     GPIOA
#define ENC_CSN_PIN  GPIO_Pin_4
#define ENC_CLK_PIN  GPIO_Pin_5
#define ENC_DO_PIN   GPIO_Pin_6

#define CSN_HIGH()   GPIO_SetBits(ENC_PORT, ENC_CSN_PIN)
#define CSN_LOW()    GPIO_ResetBits(ENC_PORT, ENC_CSN_PIN)
#define CLK_HIGH()   GPIO_SetBits(ENC_PORT, ENC_CLK_PIN)

static int16_t  s_adc2_cal = 0;
static uint32_t s_enc_last = 0;

/* ---------------------------------------------------------------- ADC1 电流 */
/* 连续转换 + DMA 循环: ADCCLK=12MHz, 实测约 487 kHz(25 个 ADC 周期)
 * 电流环 10kHz -> 采样周期 100us, 约 48.7 点.
 * 环形缓冲 64 点; 每次最多处理最近 CUR_MAX_N=56 点(≈115us),
 * 正常一拍能完整覆盖 100us 窗口; 仅在长时间阻塞后跳过最旧的样本. */
#define CUR_NSAMP  64        /* DMA 环形缓冲点数。10kHz 电流环 100us 约 49 点,
                              * 64 点留余量, 也限制阻塞后最多追平 63 点 */

static volatile uint16_t s_cur_adc[CUR_NSAMP];
static volatile uint32_t s_cur_avg = 2048u*16u; /* 平均幅值 Q4 定点(×16), 保留亚码分辨率 */
static volatile uint32_t s_cur_hold = 2048u*16u;/* 环路执行那一刻的快照(Q4), 遥测用 */
static volatile uint16_t s_cur_pos = 0;      /* 上次处理到的 DMA 位置 */
static volatile uint8_t  s_cur_busy = 0;     /* 突发采集期间置 1, 暂停平均 */
static volatile uint16_t s_cur_zero_q4 = 2048u*16u;      /* ADC 零点(Q4) */
static volatile uint16_t s_cur_zero_mag_q4 = 0u;         /* 零电流整流底噪(Q4) */

/* 电流零点校准：先收 1024 点原始采样求 ADC 中点，再收 1024 点
 * 求相对于该中点的平均绝对偏差，作为零电流时的整流底噪。 */
#define CUR_CAL_NSAMP   1024u
static volatile uint8_t  s_cur_cal_state = 0u;  /* 0=idle 1=raw 2=mag 3=done */
static volatile uint32_t s_cur_cal_sum = 0u;
static volatile uint32_t s_cur_cal_count = 0u;
static volatile uint16_t s_cur_cal_zero_q4 = 0u;
static volatile uint16_t s_cur_cal_mag_q4 = 0u;

void sens_cur_init(void)
{
    ADC_InitTypeDef  adc  = {0};
    GPIO_InitTypeDef gpio = {0};
    DMA_InitTypeDef  dma  = {0};

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_ADC1, ENABLE);
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);
    RCC_ADCCLKConfig(RCC_PCLK2_Div6);          /* ADCCLK = 12 MHz */

    gpio.GPIO_Pin  = GPIO_Pin_0;               /* PA0 = ADC1_IN0 */
    gpio.GPIO_Mode = GPIO_Mode_AIN;
    GPIO_Init(GPIOA, &gpio);

    DMA_DeInit(DMA1_Channel1);
    ADC_DeInit(ADC1);

    /* 单通道 + 连续转换 + DMA 循环(不用外部触发, 全速跑) */
    adc.ADC_Mode               = ADC_Mode_Independent;
    adc.ADC_ScanConvMode       = DISABLE;
    adc.ADC_ContinuousConvMode = ENABLE;
    adc.ADC_ExternalTrigConv   = ADC_ExternalTrigConv_None;
    adc.ADC_DataAlign          = ADC_DataAlign_Right;
    adc.ADC_NbrOfChannel       = 1;
    ADC_Init(ADC1, &adc);

    ADC_RegularChannelConfig(ADC1, ADC_Channel_0, 1, ADC_SampleTime_13Cycles5);

    dma.DMA_PeripheralBaseAddr = (uint32_t)&ADC1->RDATAR;
    dma.DMA_MemoryBaseAddr     = (uint32_t)&s_cur_adc[0];
    dma.DMA_DIR                = DMA_DIR_PeripheralSRC;
    dma.DMA_BufferSize         = CUR_NSAMP;
    dma.DMA_PeripheralInc      = DMA_PeripheralInc_Disable;
    dma.DMA_MemoryInc          = DMA_MemoryInc_Enable;
    dma.DMA_PeripheralDataSize = DMA_PeripheralDataSize_HalfWord;
    dma.DMA_MemoryDataSize     = DMA_MemoryDataSize_HalfWord;
    dma.DMA_Mode               = DMA_Mode_Circular;
    dma.DMA_Priority           = DMA_Priority_VeryHigh;
    dma.DMA_M2M                = DMA_M2M_Disable;
    DMA_Init(DMA1_Channel1, &dma);

    ADC_Cmd(ADC1, ENABLE);
    ADC_BufferCmd(ADC1, DISABLE);

    ADC_ResetCalibration(ADC1);
    while(ADC_GetResetCalibrationStatus(ADC1));
    ADC_StartCalibration(ADC1);
    while(ADC_GetCalibrationStatus(ADC1));

    /* 不再用 DMA 传输完成中断: 改由 TIM3 更新中断(每半个 PWM 周期一次)
     * 读 DMA 当前位置, 对"上次到现在"的所有采样点求平均 —— 窗口严格等于
     * 半个 PWM 周期, 纹波在数学上完全抵消(中心对齐波形对称, 半周期平均
     * 等于整周期平均)。 */
    DMA_ClearFlag(DMA1_FLAG_TC1);
    DMA_ITConfig(DMA1_Channel1, DMA_IT_TC, DISABLE);

    ADC_DMACmd(ADC1, ENABLE);
    DMA_Cmd(DMA1_Channel1, ENABLE);
    ADC_SoftwareStartConvCmd(ADC1, ENABLE);

    s_cur_pos = 0;
    s_cur_avg = 2048u*16u;
}

/* 在 DMA 传输完成中断里调用(20.1 kHz): 对一整个缓冲取"幅值平均"
 * 低边检流(AT8236 ISEN)在导通段和续流段电流方向相反, 但幅值都等于
 * 电机电流, 所以先取 |x-2048| 再平均, 得到的就是平均电流幅值。
 * 符号由 IN1/IN2 决定, 不在这里处理。 */
/* 每次最多处理的样本数: 10kHz 电流环 100us ≈ 48.7 点,
 * 56 点覆盖完整周期并留余量; 阻塞后最多只处理最近 56 点. */
#define CUR_MAX_N   56u

void sens_cur_avg_isr(void)
{
    uint16_t pos, n, i, idx;
    uint32_t sum = 0;

    if(s_cur_busy) { return; }

    /* DMA 的 CNTR 是递减的剩余计数, 换成"已写到的位置" */
    pos = (uint16_t)(CUR_NSAMP - DMA_GetCurrDataCounter(DMA1_Channel1));
    if(pos >= CUR_NSAMP) { pos = 0u; }

    n = (uint16_t)((pos + CUR_NSAMP - s_cur_pos) % CUR_NSAMP);
    if(n == 0u) { return; }

    /* 【① 每次最多处理 CUR_MAX_N 个样本】
     * 10kHz 电流环每拍约 49 个新样本, 56 点足够覆盖完整 100us 窗口;
     * 长时间阻塞(如 Flash 保存)时只取最近 56 点, 跳过旧样本,
     * 避免一次追平大量数据把 ISR 拖长。 */
    if(n > CUR_MAX_N)
    {
        s_cur_pos = (uint16_t)((pos + CUR_NSAMP - CUR_MAX_N) % CUR_NSAMP);
        n = CUR_MAX_N;
    }

    /* 出厂校准采样期间暂停正常电流平均。 */
    if(s_cur_cal_state == 1u)
    {
        for(i = 0; i < n; i++)
        {
            idx = (uint16_t)((s_cur_pos + i) % CUR_NSAMP);
            sum += (uint32_t)s_cur_adc[idx];
        }
        s_cur_cal_sum += sum;
        s_cur_cal_count += n;
        s_cur_pos = pos;
        if(s_cur_cal_count >= CUR_CAL_NSAMP)
        {
            uint32_t z = (s_cur_cal_sum * 16u + (s_cur_cal_count / 2u))
                       / s_cur_cal_count;
            if(z > 65535u) { z = 65535u; }
            s_cur_cal_zero_q4 = (uint16_t)z;
            s_cur_cal_sum = 0u;
            s_cur_cal_count = 0u;
            s_cur_cal_state = 2u;
        }
        return;
    }
    if(s_cur_cal_state == 2u)
    {
        for(i = 0; i < n; i++)
        {
            int32_t d;
            idx = (uint16_t)((s_cur_pos + i) % CUR_NSAMP);
            d = (int32_t)s_cur_adc[idx] * 16 - (int32_t)s_cur_cal_zero_q4;
            sum += (uint32_t)((d < 0) ? -d : d);
        }
        s_cur_cal_sum += sum;
        s_cur_cal_count += n;
        s_cur_pos = pos;
        if(s_cur_cal_count >= CUR_CAL_NSAMP)
        {
            uint32_t m = (s_cur_cal_sum + (s_cur_cal_count / 2u))
                       / s_cur_cal_count;
            if(m > 65535u) { m = 65535u; }
            s_cur_cal_mag_q4 = (uint16_t)m;
            s_cur_cal_sum = 0u;
            s_cur_cal_count = 0u;
            s_cur_cal_state = 3u;
        }
        return;
    }
    if(s_cur_cal_state == 3u)
    {
        s_cur_pos = pos;
        return;
    }

    for(i = 0; i < n; i++)
    {
        int32_t d;
        idx = (uint16_t)((s_cur_pos + i) % CUR_NSAMP);
        d   = (int32_t)s_cur_adc[idx] * 16 - (int32_t)s_cur_zero_q4;
        sum += (uint32_t)((d < 0) ? -d : d);
    }
    s_cur_pos = pos;
    /* Q4 定点: sum 已经是 Q4，平均直接保留 0.1mA 分辨率。再减去
     * 工厂校准得到的零电流整流底噪（没有校准时为 0）。 */
    {
        uint32_t mag = (sum + (n / 2u)) / n;
        if(mag > (uint32_t)s_cur_zero_mag_q4)
        {
            mag -= (uint32_t)s_cur_zero_mag_q4;
        }
        else
        {
            mag = 0u;
        }
        s_cur_avg = 2048u * 16u + mag;
    }
}

/* 最近一个采样点的幅值 */
uint16_t sens_cur_adc(void)
{
    uint16_t idx = (s_cur_pos == 0u) ? (uint16_t)(CUR_NSAMP - 1u) : (uint16_t)(s_cur_pos - 1u);
    int32_t  d   = (int32_t)s_cur_adc[idx] * 16 - (int32_t)s_cur_zero_q4;
    return (uint16_t)(2048u + (uint32_t)((d < 0) ? -d : d) / 16u);
}

void sens_cur_set_zero_q4(uint16_t zero_q4, uint16_t mag_zero_q4)
{
    s_cur_zero_q4 = zero_q4;
    s_cur_zero_mag_q4 = mag_zero_q4;
}

void sens_cur_cal_start(void)
{
    s_cur_cal_sum = 0u;
    s_cur_cal_count = 0u;
    s_cur_cal_zero_q4 = 0u;
    s_cur_cal_mag_q4 = 0u;
    s_cur_cal_state = 1u;
}

uint8_t sens_cur_cal_done(void)
{
    return (s_cur_cal_state == 3u) ? 1u : 0u;
}

uint8_t sens_cur_cal_get(uint16_t *zero_q4, uint16_t *mag_zero_q4)
{
    if(s_cur_cal_state != 3u) { return 0u; }
    if(zero_q4 != NULL) { *zero_q4 = s_cur_cal_zero_q4; }
    if(mag_zero_q4 != NULL) { *mag_zero_q4 = s_cur_cal_mag_q4; }
    return 1u;
}

void sens_cur_cal_abort(void)
{
    s_cur_cal_sum = 0u;
    s_cur_cal_count = 0u;
    s_cur_cal_state = 0u;
}

/* 环路执行那一刻的平均值快照。
 * 环路内部直接读 s_cur_avg(最新值, 延迟半个周期);
 * 遥测读 s_cur_hold(与环路同一个值) —— 这样既保证环路新鲜,
 * 又保证遥测显示的和环路实际用的是同一个数(不会出现 2 倍偏差)。
 * 历史教训: 之前遥测读 s_cur_avg 而环路延迟一个周期执行,
 * 两者的取样相位不同, 实测出现过 2 倍偏差。 */
uint16_t sens_cur_adc_avg(void)
{
    return (uint16_t)(s_cur_hold / 16u);
}

/* 环路用: Q4 定点平均(分辨率 0.1mA) */
uint32_t sens_cur_avg_q4(void)
{
    return s_cur_avg;
}

void sens_cur_hold(void)
{
    s_cur_hold = s_cur_avg;
}

/* 环路内部用: 最新值(延迟半个周期, 比快照新鲜) */


/* ------------------------------------------------------- 突发采集(诊断) */
int sens_burst_capture(uint16_t *buf, uint16_t n)
{
    ADC_InitTypeDef adc = {0};
    DMA_InitTypeDef dma = {0};
    uint32_t guard;

    if(n == 0 || n > BURST_MAX) { return -1; }

    s_cur_busy = 1;                 /* 暂停电流平均, 避免拿到无效数据 */

    /* 停掉触发模式; 突发期间关闭 DMA 中断, 避免电流环拿到无效数据 */
    DMA_ITConfig(DMA1_Channel1, DMA_IT_TC, DISABLE);
    ADC_ExternalTrigConvCmd(ADC1, DISABLE);
    ADC_Cmd(ADC1, DISABLE);
    DMA_Cmd(DMA1_Channel1, DISABLE);
    DMA_DeInit(DMA1_Channel1);

    /* 连续转换全速跑 -> ADCCLK/(13.5+12.5) ≈ 460 kHz */
    adc.ADC_Mode               = ADC_Mode_Independent;
    adc.ADC_ScanConvMode       = DISABLE;
    adc.ADC_ContinuousConvMode = ENABLE;
    adc.ADC_ExternalTrigConv   = ADC_ExternalTrigConv_None;
    adc.ADC_DataAlign          = ADC_DataAlign_Right;
    adc.ADC_NbrOfChannel       = 1;
    ADC_Init(ADC1, &adc);
    ADC_RegularChannelConfig(ADC1, ADC_Channel_0, 1, ADC_SampleTime_13Cycles5);
    ADC_Cmd(ADC1, ENABLE);

    dma.DMA_PeripheralBaseAddr = (uint32_t)&ADC1->RDATAR;
    dma.DMA_MemoryBaseAddr     = (uint32_t)buf;
    dma.DMA_DIR                = DMA_DIR_PeripheralSRC;
    dma.DMA_BufferSize         = n;
    dma.DMA_PeripheralInc      = DMA_PeripheralInc_Disable;
    dma.DMA_MemoryInc          = DMA_MemoryInc_Enable;
    dma.DMA_PeripheralDataSize = DMA_PeripheralDataSize_HalfWord;
    dma.DMA_MemoryDataSize     = DMA_MemoryDataSize_HalfWord;
    dma.DMA_Mode               = DMA_Mode_Normal;
    dma.DMA_Priority           = DMA_Priority_VeryHigh;
    dma.DMA_M2M                = DMA_M2M_Disable;
    DMA_Init(DMA1_Channel1, &dma);

    DMA_ClearFlag(DMA1_FLAG_TC1);
    ADC_DMACmd(ADC1, ENABLE);
    DMA_Cmd(DMA1_Channel1, ENABLE);
    ADC_SoftwareStartConvCmd(ADC1, ENABLE);

    guard = 20000000u;
    while(DMA_GetFlagStatus(DMA1_FLAG_TC1) == RESET)
    {
        if(--guard == 0u) { break; }
    }

    ADC_SoftwareStartConvCmd(ADC1, DISABLE);
    ADC_Cmd(ADC1, DISABLE);
    ADC_DMACmd(ADC1, DISABLE);
    DMA_Cmd(DMA1_Channel1, DISABLE);
    DMA_ClearFlag(DMA1_FLAG_TC1);

    sens_cur_init();               /* 恢复触发 + DMA 循环 */
    s_cur_busy = 0;
    return 0;
}

/* ------------------------------------------------------- ADC2 温度 / 电压 */
void sens_temp_init(void)
{
    ADC_InitTypeDef  adc  = {0};
    GPIO_InitTypeDef gpio = {0};

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_ADC2, ENABLE);
    RCC_ADCCLKConfig(RCC_PCLK2_Div6);

    /* PA7 = 温度, PA1 = 母线电压 */
    gpio.GPIO_Pin  = GPIO_Pin_7 | GPIO_Pin_1;
    gpio.GPIO_Mode = GPIO_Mode_AIN;
    GPIO_Init(GPIOA, &gpio);

    ADC_DeInit(ADC2);
    adc.ADC_Mode               = ADC_Mode_Independent;
    adc.ADC_ScanConvMode       = DISABLE;
    adc.ADC_ContinuousConvMode = DISABLE;
    adc.ADC_ExternalTrigConv   = ADC_ExternalTrigConv_None;
    adc.ADC_DataAlign          = ADC_DataAlign_Right;
    adc.ADC_NbrOfChannel       = 1;
    ADC_Init(ADC2, &adc);

    ADC_Cmd(ADC2, ENABLE);
    ADC_BufferCmd(ADC2, DISABLE);

    ADC_ResetCalibration(ADC2);
    while(ADC_GetResetCalibrationStatus(ADC2));
    ADC_StartCalibration(ADC2);
    while(ADC_GetCalibrationStatus(ADC2));
    s_adc2_cal = Get_CalibrationValue(ADC2);
}

uint16_t sens_adc2_read(uint8_t ch)
{
    uint16_t v;
    int32_t  t;

    ADC_RegularChannelConfig(ADC2, ch, 1, ADC_SampleTime_239Cycles5);
    ADC_SoftwareStartConvCmd(ADC2, ENABLE);
    while(ADC_GetFlagStatus(ADC2, ADC_FLAG_EOC) == RESET);
    v = ADC_GetConversionValue(ADC2);

    t = (int32_t)v + s_adc2_cal;
    if(t < 0)    { t = 0; }
    if(t > 4095) { t = 4095; }
    return (uint16_t)t;
}

uint16_t sens_adc2_read_avg(uint8_t ch, uint8_t n)
{
    uint32_t sum = 0;
    uint8_t  i;

    if(n == 0) { n = 1; }
    for(i = 0; i < n; i++) { sum += sens_adc2_read(ch); }
    return (uint16_t)(sum / n);
}

uint16_t sens_temp_raw(void)
{
    return sens_adc2_read(ADC_Channel_7);
}

uint16_t sens_temp_raw_avg(uint8_t n)
{
    return sens_adc2_read_avg(ADC_Channel_7, n);
}

float sens_temp_mv(uint16_t raw)
{
    return (float)raw * TEMP_VREF_MV / 4095.0f;
}

float sens_temp_ohm(uint16_t raw)
{
    float v_mv = sens_temp_mv(raw);
    float rb, inv_r;

    if(v_mv < 5.0f || v_mv > (TEMP_VREF_MV - 5.0f)) { return -1.0f; }

    rb    = TEMP_R_PULL * v_mv / (TEMP_VREF_MV - v_mv);
    inv_r = (1.0f / rb) - (1.0f / TEMP_R_PAR);
    if(inv_r <= 0.0f) { return -1.0f; }
    return 1.0f / inv_r;
}

float sens_temp_celsius(uint16_t raw)
{
    float r = sens_temp_ohm(raw);

    if(r < 0.0f) { return -999.0f; }

    return (1.0f / ((1.0f / TEMP_T0_K) + (logf(r / TEMP_NTC_R0) / TEMP_NTC_B))) - 273.15f;
}

/* ------------------------------------------------------------ MT6701 SPI */
/* ---- 编码器 SPI+DMA: 后台收取, 每 tick 只读内存 ---- */
static volatile uint8_t s_enc_rx[4];
static volatile uint8_t s_enc_busy = 0;
static volatile uint32_t s_enc_val = 0;
static volatile uint8_t s_enc_new = 0;

/* ---- SPI+DMA 自检(用 openocd 读取) ---- */
volatile uint32_t g_enc_blk = 0;     /* 阻塞读结果 */
volatile uint32_t g_enc_dma = 0;     /* DMA 读结果 */
volatile uint32_t g_enc_dma_tc = 0;  /* 1=DMA 完成 */
volatile uint32_t g_enc_dma_err = 0; /* 错误码 */

static void enc_dma_init(void)
{
    DMA_InitTypeDef d = {0};

    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);

    DMA_ClearFlag(DMA1_FLAG_TC3 | DMA1_FLAG_TC2);

    /* 只配 RX DMA。TX 用软件轮询 TXE 写字节(4 字节 @12MHz 约 2.7us),
     * 不需要 TX DMA。之前的 DMA1_Channel3 配置是死代码, 已删除。 */

    /* RX: SPI1->DATAR -> 内存 */
    DMA_DeInit(DMA1_Channel2);
    d.DMA_PeripheralBaseAddr = (uint32_t)(&SPI1->DATAR);
    d.DMA_MemoryBaseAddr     = (uint32_t)s_enc_rx;
    d.DMA_DIR                = DMA_DIR_PeripheralSRC;
    DMA_Init(DMA1_Channel2, &d);

    SPI_I2S_DMACmd(SPI1, SPI_I2S_DMAReq_Rx, ENABLE);   /* 只开 RX 请求, TX 手动写 */
}

/* 启动一次后台采样(非阻塞) */
void sens_enc_start(void)
{
    if(s_enc_busy) { return; }
    CSN_LOW();
    Delay_Us(1);
    s_enc_busy = 1;
    DMA_Cmd(DMA1_Channel2, DISABLE);
    DMA1_Channel2->CNTR  = 4;
    DMA1_Channel2->MADDR = (uint32_t)s_enc_rx;
    DMA_ClearFlag(DMA1_FLAG_TC2);
    DMA_Cmd(DMA1_Channel2, ENABLE);

    /* 手动写 4 字节产生时钟(不等 RXNE, DMA 负责收) */
    {
        uint8_t i;
        for(i = 0; i < 4u; i++)
        {
            uint32_t g = 100000u;
            while(SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_TXE) == RESET)
            {
                if(--g == 0u) { break; }
            }
            SPI_I2S_SendData(SPI1, 0xFF);
        }
    }
}

/* DMA 完成中断里调用 */
void sens_enc_dma_isr(void)
{
    if(DMA_GetITStatus(DMA1_IT_TC2) != RESET)
    {
        uint32_t v;
        DMA_ClearITPendingBit(DMA1_IT_TC2);
        CSN_HIGH();          /* (SPI DMA 方案未启用, 见 sens_enc_start 注释) */
        v = ((uint32_t)s_enc_rx[0] << 24) | ((uint32_t)s_enc_rx[1] << 16)
          | ((uint32_t)s_enc_rx[2] << 8)  |  (uint32_t)s_enc_rx[3];
        s_enc_val = (v >> 7) & 0x00FFFFFFu;
        s_enc_new = 1;
        s_enc_busy = 0;
        DMA_Cmd(DMA1_Channel2, DISABLE);
    }
}

/* 自检: 阻塞读一次, 再用 DMA 读一次, 结果都存起来比对 */
void sens_enc_dma_selftest(void)
{
    uint32_t guard;

    enc_dma_init();

    g_enc_blk = sens_enc_read32();

    Delay_Ms(1);              /* 给编码器留恢复时间 */
    CSN_LOW();
    Delay_Ms(1);

    DMA_Cmd(DMA1_Channel2, DISABLE);
    DMA1_Channel2->CNTR  = 4;
    DMA1_Channel2->MADDR = (uint32_t)s_enc_rx;
    DMA_ClearFlag(DMA1_FLAG_TC2);
    DMA_Cmd(DMA1_Channel2, ENABLE);
    {
        uint8_t i;
        for(i = 0; i < 4u; i++)
        {
            uint32_t g = 100000u;
            while(SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_TXE) == RESET)
            {
                if(--g == 0u) { break; }
            }
            SPI_I2S_SendData(SPI1, 0xFF);
        }
    }

    guard = 500000u;
    while(DMA_GetFlagStatus(DMA1_FLAG_TC2) == RESET)
    {
        if(--guard == 0u) { break; }
    }
    CSN_HIGH();

    g_enc_dma_tc  = (guard != 0u) ? 1u : 0u;
    g_enc_dma_err = (uint32_t)(DMA1_Channel2->CNTR & 0xFFFFu);   /* 剩余计数 */
    g_enc_dma = ((uint32_t)s_enc_rx[0] << 24) | ((uint32_t)s_enc_rx[1] << 16)
              | ((uint32_t)s_enc_rx[2] << 8)  |  (uint32_t)s_enc_rx[3];

    DMA_Cmd(DMA1_Channel2, DISABLE);
}

uint8_t sens_enc_dma_ok(void) { return s_enc_new; }
uint32_t sens_enc_last(void) { s_enc_new = 0; return s_enc_val; }

void sens_enc_init(void)
{
    GPIO_InitTypeDef gpio = {0};
    SPI_InitTypeDef  spi  = {0};

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_SPI1, ENABLE);

    gpio.GPIO_Pin   = GPIO_Pin_4;
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);
    GPIO_SetBits(GPIOA, GPIO_Pin_4);

    gpio.GPIO_Pin  = GPIO_Pin_5;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin  = GPIO_Pin_6;
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOA, &gpio);

    /* 全双工模式但不配 PA7(保留模拟输入), 避开双向 RX 模式 BSY 不释放的问题 */
    spi.SPI_Direction         = SPI_Direction_2Lines_FullDuplex;
    spi.SPI_Mode              = SPI_Mode_Master;
    spi.SPI_DataSize          = SPI_DataSize_8b;
    spi.SPI_CPOL              = SPI_CPOL_High;
    spi.SPI_CPHA              = SPI_CPHA_2Edge;
    spi.SPI_NSS               = SPI_NSS_Soft;
    spi.SPI_BaudRatePrescaler = SPI_BaudRatePrescaler_8;   /* 12 MHz, 32 位约 2.7us */
    spi.SPI_FirstBit          = SPI_FirstBit_MSB;
    spi.SPI_CRCPolynomial     = 7;
    SPI_Init(SPI1, &spi);

    SPI_SSOutputCmd(SPI1, DISABLE);
    SPI_NSSInternalSoftwareConfig(SPI1, SPI_NSSInternalSoft_Set);
    SPI_Cmd(SPI1, ENABLE);

    CLK_HIGH();
    CSN_HIGH();

    (void)sens_enc_read_raw();     /* 上电首次空读预热 */
}

uint32_t sens_enc_read32(void)
{
    uint32_t v = 0;
    uint8_t  b;
    int      i;

    CSN_LOW();
    Delay_Us(2);                   /* MT6701 要求 CSN->首个 CLK >= 100ns */

    for(i = 0; i < 4; i++)
    {
        uint32_t guard = 100000u;
        while(SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_TXE) == RESET)
        {
            if(--guard == 0u) { break; }
        }
        SPI_I2S_SendData(SPI1, 0xFF);

        guard = 100000u;
        while(SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_RXNE) == RESET)
        {
            if(--guard == 0u) { break; }
        }
        b = (uint8_t)SPI_I2S_ReceiveData(SPI1);
        v = (v << 8) | b;
    }

    CSN_HIGH();
    return v;
}

uint32_t sens_enc_read_raw(void)
{
    /* 实测帧前有 1 个固定前导位, 有效 24 位窗口在 [30:7] */
    s_enc_last = (sens_enc_read32() >> 7) & 0x00FFFFFFu;
    return s_enc_last;
}

uint8_t sens_enc_crc_calc(uint32_t raw)
{
    uint32_t data18 = (raw >> 6) & 0x3FFFFu;
    uint8_t  crc = 0;
    int      i;

    for(i = 17; i >= 0; i--)
    {
        uint8_t bit = (uint8_t)((data18 >> i) & 1u);
        uint8_t msb = (uint8_t)((crc >> 5) & 1u);

        crc = (uint8_t)((crc << 1) & 0x3Fu);
        if(msb ^ bit) { crc ^= 0x03u; }
    }
    return crc;
}

uint8_t sens_enc_crc_ok(uint32_t raw)
{
    return (uint8_t)(sens_enc_crc_calc(raw) == (uint8_t)(raw & 0x3Fu));
}

/* ================= 速度估计 =================
 * 编码器 14 位, 20 kHz 采样 -> 1 个计数/采样 = 73.2 rpm,
 * 直接用相邻差分噪声比满速还大。这里做两路:
 *   1) M 步差分(窗口 2ms), 作为对照基线
 *   2) 二阶跟踪观测器(PLL), 低噪声低延迟
 * 速度单位: rpm x 10
 */
#define ENC_CPR      16384.0f
#define PLL_DT       (1.0f/4000.0f)  /* 4 kHz: 实测 4k->8k 无改善, 量化已不是瓶颈 */

static float   s_pll_th = 0.0f;     /* 估计角度(计数) */
static float   s_pll_w  = 0.0f;     /* 估计角速度(计数/秒) */
/* wn=80Hz, zeta=1, dt=0.5ms(2kHz): K1=2*w*dt=0.503, K2=w^2*dt=126.3
 * 提高到 80Hz 后速度环带宽从 16.6 提升到 19.7Hz(PLL 滞后是主要瓶颈) */
static float   s_pll_k1 = 0.471239f;   /* PLL 150Hz @4kHz */
static float   s_pll_k2 = 222.066099f;
static float   s_pll_bw = 150.0f;      /* 当前 PLL 带宽(Hz), 供参数回传上报 */
static float   s_pll_err = 0.0f;
static int16_t s_hist[4];          /* 2 kHz 下 4 步 = 2ms 窗口 */
static uint8_t s_hist_i = 0, s_hist_n = 0;
static int16_t s_last_th = -1;

void sens_vel_set_bw(float hz)
{
    float wn = 6.2831853f * hz;
    s_pll_bw = hz;
    s_pll_k1 = 2.0f * wn * PLL_DT;
    s_pll_k2 = wn * wn * PLL_DT;
}

float sens_pll_bw(void) { return s_pll_bw; }

/* ---------------- 速度估计: N 步差分 + 一阶低通 ----------------
 * 【实测对比结论】2kHz 采样下：
 *   差分(2ms)+低通(200Hz):  带宽 12.6 Hz, 噪声 sd 1.45
 *   二阶 PLL(80Hz):         带宽 19.7 Hz, 噪声 sd 1.14
 * 提高到 Kp=300 后差分仍只到 13.5Hz(饱和), PLL 明显更优。
 * 原因：PLL 滤波的是角度(斜坡信号), 差分放大的是量化噪声。
 * 结论：保留 PLL, 此函数仅作对照保留。
 * 2kHz 采样下, 单点量化 = 7.3rpm, 必须靠差分窗口平均。
 * 4 步差分 = 2ms 窗口(平均延迟 1ms), 再套一阶低通压量化噪声。
 * 相比二阶 PLL: 噪声相当但延迟更小(1.8ms vs 4ms)。
 */
#define VEL_N      4
static int16_t s_vhist[VEL_N];
static uint8_t s_vi = 0, s_vn = 0;
static float   s_vf = 0.0f;         /* 低通状态(rpm) */
static float   s_valpha = 0.466f;   /* 200Hz @2kHz */
static float   s_vel_fc = 200.0f;   /* 当前差分低通截止频率(Hz), 供参数回传上报 */

void sens_vel_set_fc(float hz)
{
    float a;
    if(hz < 1.0f)   { hz = 1.0f; }
    if(hz > 900.0f) { hz = 900.0f; }
    s_vel_fc = hz;
    a = 1.0f - expf(-6.2831853f * hz / 2000.0f);
    if(a < 0.01f) { a = 0.01f; }
    if(a > 1.0f)  { a = 1.0f; }
    s_valpha = a;
}

float sens_vel_alpha(void) { return s_valpha; }
float sens_vel_fc(void)    { return s_vel_fc; }

int16_t sens_vel_step(uint16_t theta14)
{
    int16_t cur = (int16_t)(theta14 & 0x3FFF), old, d;
    float   raw;

    s_vhist[s_vi] = cur;
    s_vi = (uint8_t)((s_vi + 1u) % VEL_N);
    if(s_vn < VEL_N) { s_vn++; return 0; }

    old = s_vhist[s_vi];
    d = (int16_t)(cur - old);
    if(d >  8192) { d -= 16384; }
    if(d < -8192) { d += 16384; }

    raw = (float)d / ((float)VEL_N * PLL_DT) / ENC_CPR * 60.0f;
    s_vf += (raw - s_vf) * s_valpha;
    return (int16_t)(s_vf * 10.0f);
}

/* 输入 14 位角度, 返回 PLL 估计的速度(rpm x10) */
volatile uint32_t g_pll_cnt = 0;
/* 由 TIM3 中断(1kHz)更新, 主循环只读 */
volatile uint32_t g_enc_cache = 0;
volatile uint8_t  g_enc_ok    = 0;
volatile int16_t  g_vel_pll   = 0;
volatile uint16_t g_vel_th    = 0;
volatile int16_t  g_vel_raw   = 0;   /* 1kHz 算出的原始速度(4点差分) */
int16_t sens_pll_step_dt(uint16_t theta14, float dt)
{
#if APP_MODE_DEBUG
    g_pll_cnt++;
#endif
    float err;

    if(s_last_th < 0)                       /* 首次: 用测量值初始化 */
    {
        s_pll_th = (float)(int16_t)(theta14 & 0x3FFF);
        s_pll_w  = 0.0f;
        s_last_th = (int16_t)theta14;
    }

    err = (float)(int16_t)(theta14 & 0x3FFF) - s_pll_th;
    if(err >  8192.0f) { err -= ENC_CPR; }
    if(err < -8192.0f) { err += ENC_CPR; }
    s_pll_err = err;

    s_pll_th += s_pll_w * dt + s_pll_k1 * err * (dt / PLL_DT);
    s_pll_w  += s_pll_k2 * err * (dt / PLL_DT);

    if(s_pll_th >= ENC_CPR) { s_pll_th -= ENC_CPR; }
    if(s_pll_th <  0.0f)    { s_pll_th += ENC_CPR; }

    /* 计数/秒 -> rpm x10
     * 取反: 实测"正占空比驱动"时编码器计数是递减的, 这里统一成
     * "正转速 = 正占空比方向", 让速度给定、反馈、显示三者符号一致。 */
    return (int16_t)(-s_pll_w / ENC_CPR * 60.0f * 10.0f);
}

int16_t sens_pll_step(uint16_t theta14) { return sens_pll_step_dt(theta14, PLL_DT); }

/* M 步差分基线(窗口 M 个采样) */
int16_t sens_vel_diff(uint16_t theta14)
{
    int16_t cur = (int16_t)(theta14 & 0x3FFF), old, d;

    s_hist[s_hist_i] = cur;
    s_hist_i = (uint8_t)((s_hist_i + 1u) % 4u);
    if(s_hist_n < 4u) { s_hist_n++; }
    if(s_hist_n < 4u) { return 0; }

    old = s_hist[s_hist_i];                  /* 最老的那个 */
    d = (int16_t)(cur - old);
    if(d >  8192) { d -= 16384; }
    if(d < -8192) { d += 16384; }

    /* d 个计数 / (3 * dt) -> rpm x10
     * 缓冲里 4 个采样点(最新 + 3 个历史), cur 减去最老的那个 = 3 个采样间隔。
     * 符号与 PLL 统一(正转速 = 正占空比方向), 否则图上两条线会反号。 */
    return (int16_t)(-(float)d / (3.0f * PLL_DT) / ENC_CPR * 60.0f * 10.0f);
}

float sens_pll_theta(void) { return s_pll_th; }
float sens_pll_err(void)   { return s_pll_err; }


/* ================= CSN 常低连续读验证 ================= */
/* 不带 CS 控制的 32 位 SPI 读, 用于在 CSN 已拉低时连续读 */
static uint32_t enc_read32_nocs(void)
{
    uint32_t v = 0;
    uint8_t  b;
    int      i;
    for(i = 0; i < 4; i++)
    {
        uint32_t g = 100000u;
        while(SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_TXE) == RESET) { if(--g == 0u) { break; } }
        SPI_I2S_SendData(SPI1, 0xFF);
        g = 100000u;
        while(SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_RXNE) == RESET) { if(--g == 0u) { break; } }
        b = (uint8_t)SPI_I2S_ReceiveData(SPI1);
        v = (v << 8) | b;
    }
    return v;
}

/* CSN 保持低 2ms 后读第二帧, 看数据是否更新 */
void sens_enc_cont_test(void)
{
    uint32_t v0, v1, f0, f1;
    uint16_t a0, a1;
    int n;

    printf("CONT: CSN 常低测试\r\n");

    for(n = 0; n < 4; n++)
    {
        CSN_LOW();
        Delay_Us(2);
        v0 = enc_read32_nocs();          /* 第一帧 */
        Delay_Ms(2);                     /* CSN 保持低电平等待 2ms */
        v1 = enc_read32_nocs();          /* 第二帧 */
        CSN_HIGH();
        Delay_Ms(1);                     /* 帧间给编码器恢复时间 */

        f0 = (v0 >> 7) & 0x00FFFFFFu;
        f1 = (v1 >> 7) & 0x00FFFFFFu;
        a0 = (uint16_t)((f0 >> 10) & 0x3FFF);
        a1 = (uint16_t)((f1 >> 10) & 0x3FFF);
        printf("CONT %d: raw0=%08X raw1=%08X ang0=%u ang1=%u crc0=%d crc1=%d %s\r\n",
               n, (unsigned)v0, (unsigned)v1, a0, a1,
               (int)sens_enc_crc_ok(f0), (int)sens_enc_crc_ok(f1),
               (f0 != f1) ? "CHANGED" : "same");
    }
}
