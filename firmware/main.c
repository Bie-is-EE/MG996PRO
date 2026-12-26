/********************************** (C) COPYRIGHT *******************************
 * File Name          : main.c
 * Description        : CH32V203F8U6 硬件性能测试固件
 *
 *   [主板] NTC 温度(PA7) / MT6701 编码器(SPI1: PA4 CS, PA5 SCK, PA6 MISO)
 *   [子板] 电机 AT8236(TIM3_CH3/CH4 = PB0/PB1) / 电流 INA181(PA0)
 *   [总线] USART1 半双工(PA9) + UART_DIR(PB11)
 *
 *   两种输出模式:
 *     默认 ASCII  —— 每秒一行人类可读日志
 *     二进制流    —— PC 发 'S' 进入, 500 Hz 发送 12 字节帧; 发 'X' 退出
 *
 *   PC 可在任意模式下发命令:
 *     'S' 进入二进制流      'X' 退出
 *     '+' 占空比 +25        '-' 占空比 -25      '0' 归零
 *     'M' 切换电机自动往复
 *******************************************************************************/

#include "debug.h"
#include "sensor.h"
#include "mg_cal.h"
#include "motor.h"
#include "stream.h"
#include "app_config.h"
#include "ctrl.h"
#include "dxl.h"

/* 1 = 打印 DXL 帧日志/原始字节(诊断用), 0 = 安静运行 */
#define DXL_DIAG 0
#include "prof.h"

#include <string.h>
#include <stdlib.h>

/* LED 引脚定义已移到 app_config.h (PA8) */
#define MOTOR_RAMP_MAX    250
#define MOTOR_MANUAL_STEP 25

/* TTL 总线回环自检: 会阻塞数毫秒, 默认关闭以免影响 1ms 节拍 */
#define ENABLE_BUS_ECHO   0

volatile uint32_t g_tim2_ticks = 0;

volatile uint32_t g_dbg_frames = 0;
volatile uint32_t g_cmd_ok = 0;
volatile uint32_t g_cmd_bad = 0;       /* 无法识别的命令/超长被丢弃的行 */
/* 分频用的"上次触发时刻"(单位 = ms/tick, 20kHz)。
 * 原来的 (ms % N) == 0 在自由计数器上是错的: ms 在控制节拍里每次前进 20,
 * 只有相位恰好对上才能命中 200 的倍数, 实测参数帧只有 0.3Hz(期望 100Hz)。
 * 改成 (uint32_t)(ms - last) >= N 与相位无关。 */
static __attribute__((unused)) uint32_t s_t_heart  = 0;   /* 心跳灯     */
static uint32_t s_t_temp   = 0;   /* 温度       */
static uint32_t s_t_vbus   = 0;   /* 母线电压   */
static __attribute__((unused)) uint32_t s_t_ramp   = 0;   /* 自动斜坡   */
static __attribute__((unused)) uint32_t s_t_echo   = 0;   /* 总线回环   */
static uint32_t s_t_vframe = 0;   /* 速度帧     */
static uint32_t s_t_pframe = 0;
volatile uint32_t g_pf_sent = 0;   /* 参数帧实际发送次数 */
volatile uint32_t g_pf_chk  = 0;   /* 参数帧判定次数(该块被执行次数) */   /* 目标值+参数帧 */   /* 成功解析并执行的命令数(参数回传用) */   /* 收到的配置帧数 */
volatile uint32_t g_dbg_cmd[8] = {0}; /* 按命令字统计 */

/* ---- 独立看门狗 (IWDG) ----
 * 时钟源 LSI ≈ 40kHz(实际 30~60kHz), 预分频 64 -> 625Hz
 * 重装值 312 -> 超时 ≈ 0.50s (LSI 最慢时约 0.67s, 最快时约 0.33s)
 *
 * 主循环单圈约 1ms, 最长阻塞是 bus_recv(5ms) 和 Delay_Ms(3ms),
 * 0.33s 的超时余量 60 倍以上。
 *
 * 喂狗放在主循环每圈开头。若程序跑飞(死循环/中断卡死),
 * 0.5s 内复位, 电机 PWM 引脚回到复位态(输入), AT8236 因输入悬空
 * 且无驱动而停止输出, 避免持续堵转过热。
 */
static void iwdg_init(void)
{
    IWDG_WriteAccessCmd(IWDG_WriteAccess_Enable);
    IWDG_SetPrescaler(IWDG_Prescaler_64);
    IWDG_SetReload(312);
    IWDG_ReloadCounter();
    IWDG_Enable();
}

static inline void iwdg_feed(void)
{
    IWDG_ReloadCounter();
}

/* 母线电压: PA1/ADC2_IN1，分压 10k/4.7k -> 分压比 0.3197。 */
static int32_t read_vbus_mv(void)
{
    uint32_t vraw = sens_adc2_read_avg(ADC_Channel_1, 4);
    return (int32_t)((float)vraw * 3300.0f / 4095.0f * 14.7f / 4.7f);
}

/* ---- 性能探针: TIM4 自由计数 @1MHz ---- */
volatile uint32_t g_prof[6];
volatile uint32_t g_dbg_swsent = 0, g_dbg_swblock = 0;
volatile uint32_t g_pf[10];       /* 0=ISR次数 1=ISR总耗时 2=ISR最大 3=tick数
                                   * 4=2kHz块总耗时 5=2kHz块最大 6=遥测段总 7=命令段总 */
static void prof_init(void)
{
    TIM_TimeBaseInitTypeDef t = {0};
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);
    t.TIM_Prescaler = 144u - 1u;       /* TIM4 时钟 144MHz/144 = 1MHz */
    t.TIM_Period    = 0xFFFFu;
    t.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM4, &t);
    TIM_Cmd(TIM4, ENABLE);
}
#define NOW_US()   ((uint32_t)(TIM4->CNT))
#define DT_US(a,b) ((uint16_t)((uint16_t)(b) - (uint16_t)(a)))
/* 由 TIM3 中断(1kHz)更新, 主循环只读 -> 必须 volatile */
volatile int16_t  g_vel_diff = 0;
static volatile int16_t g_duty_req = 0;
static volatile uint8_t g_duty_req_flag = 0;
volatile uint32_t g_tele_rate  = 20000;  /* 遥测节拍 Hz(TIM2, 与电流环无关) */

/* 注意: ms 不是毫秒! 它是 TIM2 的 tick 计数, 频率 = g_tele_rate(默认 20000Hz)。
 * 所以 ms % 40 = 500Hz, ms % 500 = 40Hz。命名是历史遗留, 容易看错。 */

/* 设置遥测节拍: TIM2 按 SystemCoreClock 直计(APB1 = SYSCLK), ARR = clk/rate - 1 */
static __attribute__((unused)) void set_tele_rate(uint32_t hz)
{
    if(hz < 100u)    { hz = 100u; }
    if(hz > 40000u)  { hz = 40000u; }
    g_tele_rate = hz;
    TIM2->PSC = 0;
    TIM2->ATRLR = (uint16_t)((uint32_t)SystemCoreClock / hz - 1u);
    TIM2->CNT = 0;
}

/* ---- 文本命令: #MD=1 / #EN=1 / #REF=100 / #KP=0.2 / #KI=50 / #LIM=300 ---- */
extern volatile int16_t g_vel_pll;
static __attribute__((unused)) char    s_cmdbuf[40];
static __attribute__((unused)) uint8_t s_cmdi = 0, s_incmd = 0;
static __attribute__((unused)) uint8_t s_cmdovf = 0;   /* 1=本行超长, 丢弃不执行 */
#if USE_ASCII_CMD

static void handle_cmd(char *l)
{
    g_dbg_frames++;
    g_cmd_ok++;
    if(!strncmp(l,"MD=",3))       { ctrl_set_mode((uint8_t)atoi(l+3));       g_dbg_cmd[CFG_MODE]++; }
    else if(!strncmp(l,"EN=",3))  { ctrl_set_enable((uint8_t)atoi(l+3));     g_dbg_cmd[CFG_ENABLE]++; }
    else if(!strncmp(l,"REF=",4)) { ctrl_set_ref_ma((int16_t)atoi(l+4));     g_dbg_cmd[CFG_REF]++; }
    else if(!strncmp(l,"LIM=",4)) { ctrl_set_limit((uint16_t)atoi(l+4));     g_dbg_cmd[CFG_LIMIT]++; }
    else if(!strncmp(l,"KP=",3))  { ctrl_set_gains((float)atof(l+3), ctrl_ki()); g_dbg_cmd[CFG_KP]++; }
    else if(!strncmp(l,"KI=",3))  { ctrl_set_gains(ctrl_kp(), (float)atof(l+3)); g_dbg_cmd[CFG_KI]++; }
    else if(!strncmp(l,"LP=",3))  { ctrl_set_lpf((float)atof(l+3)); }
    else if(!strncmp(l,"SW=",3))  { ctrl_sweep_start(); }
    else if(!strncmp(l,"CLR=",4)) { ctrl_clear_fault(); }
    else if(!strncmp(l,"DUTY=",5)){ g_duty_req = (int16_t)atoi(l+5); g_duty_req_flag = 1; }
    else if(!strncmp(l,"PLL=",4)) { sens_vel_set_bw((float)atof(l+4)); }
    else if(!strncmp(l,"VKP=",4)) { ctrl_vel_set_gains((float)atof(l+4), ctrl_vel_ki()); }
    else if(!strncmp(l,"VKI=",4)) { ctrl_vel_set_gains(ctrl_vel_kp(), (float)atof(l+4)); }
    else if(!strncmp(l,"VREF=",5)){ ctrl_vel_set_ref((float)atof(l+5)); }
    else if(!strncmp(l,"VIMAX=",6)){ ctrl_vel_set_imax((uint16_t)atoi(l+6)); }
    else if(!strncmp(l,"VSW=",4)) { ctrl_vsweep_start(); }
    else if(!strncmp(l,"VBIAS=",6)){ ctrl_vsweep_set_bias((float)atof(l+6)); }
    else if(!strncmp(l,"VFC=",4)) { sens_vel_set_fc((float)atof(l+4)); }
    else if(!strncmp(l,"PREF=",5)){ ctrl_pos_goto((float)atof(l+5)); }   /* 统一走轨迹: XL330 只有一个 Goal Position */
    else if(!strncmp(l,"PKP=",4)) { ctrl_pos_set_gains((float)atof(l+4), ctrl_pos_ki(), ctrl_pos_kd()); }
    else if(!strncmp(l,"PKI=",4)) { ctrl_pos_set_gains(ctrl_pos_kp(), (float)atof(l+4), ctrl_pos_kd()); }
    else if(!strncmp(l,"PKD=",4)) { ctrl_pos_set_gains(ctrl_pos_kp(), ctrl_pos_ki(), (float)atof(l+4)); }
    else if(!strncmp(l,"PKV=",4)) { ctrl_pos_set_ff((float)atof(l+4), ctrl_pos_ka()); }
    else if(!strncmp(l,"PKA=",4)) { ctrl_pos_set_ff(ctrl_pos_kv(), (float)atof(l+4)); }
    else if(!strncmp(l,"PVMAX=",6)){ ctrl_pos_set_vmax((uint16_t)atoi(l+6)); }
    else if(!strncmp(l,"PDB=",4))  { ctrl_pos_set_db((uint16_t)atoi(l+4)); }
    else if(!strncmp(l,"VILIM=",6)){ ctrl_vel_set_ilim((float)atof(l+6)); }
    else if(!strncmp(l,"CILIM=",6)){ ctrl_cur_set_ilim((float)atof(l+6)); }
    else if(!strncmp(l,"PILIM=",6)){ ctrl_pos_set_ilim((float)atof(l+6)); }
    else if(!strncmp(l,"HDIR=",5)) { ctrl_pos_set_hdir((uint8_t)atoi(l+5)); }
    else if(!strncmp(l,"TPV=",4))   { ctrl_pos_prof((float)atof(l+4), ctrl_pos_prof_acc()); }
    else if(!strncmp(l,"TPA=",4))   { ctrl_pos_prof(ctrl_pos_prof_vel(), (float)atof(l+4)); }
    else if(!strncmp(l,"TPREF=",6)) { ctrl_pos_goto((float)atof(l+6)); }
    else if(!strncmp(l,"PDBV=",5)) { ctrl_pos_set_vgate((int16_t)atoi(l+5)); }
    else if(!strncmp(l,"PDIG=",5)) { ctrl_pos_set_igate((int16_t)atoi(l+5)); }
    else if(!strncmp(l,"PDIH=",5)) { ctrl_pos_set_ighyst((int16_t)atoi(l+5)); }
    else if(!strncmp(l,"PHOLD=",6)){ ctrl_pos_set_hold((int16_t)atoi(l+6)); }
    else if(!strncmp(l,"PSW=",4)) { ctrl_psweep_start(); }
    else if(!strncmp(l,"ECT",3))  { sens_enc_cont_test(); }
    else if(!strncmp(l,"BUST=",5)){ bus_echo_enable((uint8_t)atoi(l+5)); }
    else if(!strncmp(l,"BRDT=",5)){ bus_set_rdt((uint16_t)atoi(l+5)); }
    else if(!strncmp(l,"BTS=",4)) { bus_test_send(); }
    else if(!strncmp(l,"BNE=",4)) { extern volatile uint8_t g_bt_noecho; g_bt_noecho = (uint8_t)atoi(l+4); }
    else if(!strncmp(l,"BUSRATE=",8)){ bus_set_fps((uint32_t)atoi(l+8)); }
    else if(!strncmp(l,"SQ=",3))  /* 查询单个扫频点: #SQ=<idx> */
    {
        uint8_t i = (uint8_t)atoi(l+3);
        if(i < SWEEP_NF)
        {
            printf("SW %u %d %d\r\n",
                   (unsigned)ctrl_sweep_f(i),
                   (int)(ctrl_sweep_gain(i) * 1000.0f),
                   (int)ctrl_sweep_phase(i));
        }
        else { printf("SW_END\r\n"); }
    }
    else if(!strncmp(l,"TR=",3))  { set_tele_rate((uint32_t)atoi(l+3)); }
    else if(!strncmp(l,"BD=",3))  { bus_set_baud((uint32_t)atoi(l+3)); }
    else { g_cmd_bad++; }
}
#else
static __attribute__((unused)) void handle_cmd(char *l) { (void)l; }
#endif /* USE_ASCII_CMD */

static __attribute__((unused)) void print_x10(const char *tag, float v)
{
    int32_t s  = (int32_t)(v * 10.0f);
    int32_t ip = s / 10;
    int32_t fp = s % 10;

    if(fp < 0) { fp = -fp; }
    printf("%s%d.%d", tag, (int)ip, (int)fp);
}

static void gpio_init(void)
{
    GPIO_InitTypeDef g = {0};

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

#if ENABLE_LED
    /* 只配 PA8 这一根; PA0/PA1 由 sens_cur_init / sens_temp_init 配成模拟输入,
     * 早先这里连 PA0/PA1 一起配成推挽输出, 差点把两个 ADC 通道废掉 */
    g.GPIO_Pin   = LED_PIN;
    g.GPIO_Mode  = GPIO_Mode_Out_PP;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(LED_PORT, &g);
#endif
}

#if ENABLE_LED
/* Factory Reset 成功重启后，由 factory reset 流程预留在备份寄存器里的标记，
 * 启动时闪灯 4 次(官方行为)。IWDG 尚未开启，可以阻塞等待。 */
static void factory_reset_blink(void)
{
    uint8_t i;
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_PWR | RCC_APB1Periph_BKP, ENABLE);
    PWR_BackupAccessCmd(ENABLE);
    if((BKP_ReadBackupRegister(BKP_DR1) == DXL_FRESET_BLINK_MAGIC1) &&
       (BKP_ReadBackupRegister(BKP_DR2) == DXL_FRESET_BLINK_MAGIC2))
    {
        BKP_WriteBackupRegister(BKP_DR1, 0u);
        BKP_WriteBackupRegister(BKP_DR2, 0u);
        for(i = 0u; i < 4u; i++)
        {
            led_set(1u);
            Delay_Ms(100);
            led_set(0u);
            Delay_Ms(100);
        }
    }
}
#endif

static void tim2_init_1khz(void)
{
    TIM_TimeBaseInitTypeDef t = {0};
    NVIC_InitTypeDef        n = {0};
    uint32_t psc = SystemCoreClock / 1000000u;

    if(psc == 0u) { psc = 1u; }

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

    t.TIM_Prescaler     = 0;
    t.TIM_Period        = (uint16_t)((uint32_t)SystemCoreClock / g_tele_rate - 1u);   /* 默认 20 kHz */
    t.TIM_ClockDivision = TIM_CKD_DIV1;
    t.TIM_CounterMode   = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM2, &t);

    TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
    TIM_ITConfig(TIM2, TIM_IT_Update, ENABLE);

    n.NVIC_IRQChannel                   = TIM2_IRQn;
    n.NVIC_IRQChannelPreemptionPriority = 1;   /* 低于电流环 */
    n.NVIC_IRQChannelSubPriority        = 0;
    n.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&n);

    TIM_Cmd(TIM2, ENABLE);
}



volatile uint32_t g_loop_max_ticks = 0;   /* 主循环最大间隔(50us/单位) */
volatile uint32_t g_loop_max_at    = 0;
volatile uint32_t g_loop_cnt       = 0;



/* Bootloader 跳转前会关闭这些外设；这里在 App 最早阶段再防御性复位一次，
 * 防止异常交接状态让 Channel5 循环 DMA 继续写已复用的 .data/.bss，
 * 也避免 TIM2/USART1 遗留中断配置影响后续初始化。 */
static void handoff_quiesce(void)
{
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);

    USART_DMACmd(USART1, (uint16_t)(USART_DMAReq_Rx | USART_DMAReq_Tx), DISABLE);
    USART_ITConfig(USART1, USART_IT_IDLE, DISABLE);
    USART_ITConfig(USART1, USART_IT_RXNE, DISABLE);
    DMA_Cmd(DMA1_Channel5, DISABLE);
    DMA_DeInit(DMA1_Channel5);
    DMA_ClearFlag(DMA1_FLAG_GL5);
    USART_DeInit(USART1);
    TIM_DeInit(TIM2);

    NVIC_DisableIRQ(USART1_IRQn);
    NVIC_ClearPendingIRQ(USART1_IRQn);
    NVIC_DisableIRQ(DMA1_Channel5_IRQn);
    NVIC_ClearPendingIRQ(DMA1_Channel5_IRQn);
    NVIC_DisableIRQ(TIM2_IRQn);
    NVIC_ClearPendingIRQ(TIM2_IRQn);
}

int main(void)
{
    uint32_t last_tick = 0, ms = 0, t;
#if ENABLE_LED
    uint8_t  led = 0;
#endif
#if APP_MODE_DEBUG
    /* 自动斜坡/PWM 直控/突发采集/单字符命令都只在调试版使用 */
    uint8_t  auto_ramp = 0;
#endif
#if USE_TELEMETRY
    uint8_t  streaming = 0;      /* 遥测流开关('S'/'X' 命令控制) */
#else
    /* 正式版没有遥测: 编译期常量 0, 让编译器把所有 if(streaming) 块整段删掉,
     * 避免每 1ms 白算 ADC/编码器反算再调用空桩 */
    #define streaming 0
#endif
    uint8_t  seq = 0;
#if APP_MODE_DEBUG
    uint8_t  cmd, burst_req = 0;
#endif
#if APP_MODE_DEBUG
    static uint16_t g_burst[BURST_MAX];
#endif
    int16_t  duty = 0;
#if APP_MODE_DEBUG
    int16_t  duty_step = 10;
#endif
    int16_t  temp_x10 = 0;
    uint16_t temp_raw = 0;

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_1);
    SystemCoreClockUpdate();
    handoff_quiesce();
    Delay_Init();
#if USE_BOOT_LOG || APP_MODE_DEBUG
    USART_Printf_Init(115200);   /* WCH-Link 串口桥实测最高 115200 */
#endif

#if USE_BOOT_LOG
    printf("\r\n========================================\r\n");
    printf(" CH32V203F8U6 hardware test firmware\r\n");
    printf(" SystemClk : %u Hz\r\n", (unsigned)SystemCoreClock);
    printf(" Temp  PA7/ADC7   Encoder SPI1 PA4/5/6\r\n");
    printf(" Motor PB0/PB1    Current PA0/ADC0\r\n");
    printf("----------------------------------------\r\n");
    printf(" CMD: S=stream X=ascii +=duty+25 -=duty-25\r\n");
    printf(" Stream: USART1 TTL bus @1Mbps, 2kHz\r\n");
    printf("      0=zero  M=toggle autoramp  B=burst capture\r\n");
    printf(" MODE: 0=duty(默认) 1=current(闭环, 上位机配置)\r\n");
    printf("========================================\r\n");
#endif /* USE_BOOT_LOG */

#if USE_BOOT_LOG
    /* 打印复位原因, 便于现场判断是不是看门狗复位 */
    {
        const char *rst = "unknown";
        if(RCC_GetFlagStatus(RCC_FLAG_IWDGRST) != RESET)      { rst = "IWDG (watchdog)"; }
        else if(RCC_GetFlagStatus(RCC_FLAG_PORRST) != RESET)  { rst = "power-on"; }
        else if(RCC_GetFlagStatus(RCC_FLAG_SFTRST) != RESET)  { rst = "software"; }
        else if(RCC_GetFlagStatus(RCC_FLAG_WWDGRST) != RESET) { rst = "WWDG"; }
        printf(" Reset: %s\r\n", rst);
        RCC_ClearFlag();
    }
#endif /* USE_BOOT_LOG */

    gpio_init();
#if ENABLE_LED
    factory_reset_blink();
#endif
    tim2_init_1khz();
    sens_temp_init();
    (void)mg_cal_init();                 /* 先加载出厂校准，再启动电流/位置环 */
    sens_cur_init();
    ctrl_init();

    /* 在 motor_init() 启动电流环保护之前，先用真实 ADC 采样初始化
     * 母线电压滤波。否则保护会把静态初值 8.0V 当成真实输入，用户把
     * Max Voltage Limit 设成 7.0V 时上电就会误报过压并锁存。 */
    ctrl_set_vbus(read_vbus_mv());

    prof_init();

    /* 电流环现由 TIM3 更新中断驱动; 此处保留占位 */
    {
        NVIC_InitTypeDef nd = {0};
        /* 电流环节拍已改由 TIM3 更新中断驱动(见 motor_init),
         * DMA1_CH1 不再需要中断 */
        (void)nd;
    }
    sens_enc_init();
    motor_init();
    bus_init(4000000u);

    /* TTL 总线 TX DMA(必须在 USART 初始化之后, 否则 DMAR 位会被清掉) */
    bus_dma_init();
    {
        NVIC_InitTypeDef nt = {0};
        nt.NVIC_IRQChannel                   = DMA1_Channel4_IRQn;
        nt.NVIC_IRQChannelPreemptionPriority = 0;
        nt.NVIC_IRQChannelSubPriority        = 1;
        nt.NVIC_IRQChannelCmd                = ENABLE;
        NVIC_Init(&nt);


    }
#if APP_MODE_DEBUG
    stream_init();      /* USART2 命令接收, 正式版不需要 */
#endif
#if !APP_MODE_DEBUG
    /* 正式版: USART1 交给 Dynamixel 2.0 从站 */
    dxl_init();
#endif

    temp_raw = sens_temp_raw_avg(4);
    temp_x10 = (int16_t)(sens_temp_celsius(temp_raw) * 10.0f);

#if !APP_MODE_DEBUG
    uint32_t s_dbg_t0 = 0;      /* 诊断打印时基 */
#endif
    /* 所有外设初始化完成后再开看门狗, 避免初始化耗时导致复位 */
    iwdg_init();
#if USE_BOOT_LOG
    printf(" IWDG enabled (timeout ~0.5s)\r\n");
#endif

    /* 【诊断】主循环最大停顿(单位 50us, 基于 TIM2 20kHz 计数)。
     * 用于确认"主循环是否被阻塞" —— 若该值达到几十毫秒,
     * 主机就会因为等不到应答而报 COMM_RX_TIMEOUT(-3001)。 */
    extern volatile uint32_t g_tim2_ticks;
    uint32_t loop_last = 0;

    while(1)
    {
        {
            uint32_t lnow = g_tim2_ticks;
            if(loop_last != 0u)
            {
                uint32_t d = lnow - loop_last;
                if(d > g_loop_max_ticks) { g_loop_max_ticks = d; g_loop_max_at = lnow; }
                g_loop_cnt++;
            }
            loop_last = lnow;
        }
        iwdg_feed();
#if !APP_MODE_DEBUG
        dxl_poll();                 /* Dynamixel 2.0 从站: 收 */
        dxl_tx_poll();              /* Dynamixel 2.0 从站: 发(必须先发应答) */
        dxl_wd_poll();              /* Bus Watchdog: 主机停通信则掉扭矩 */
        dxl_cfg_poll();             /* 配置脏了就写 Flash(掉电保存)。
                                     * 一定放在发送之后: 擦除要几十 ms,
                                     * 放在前面会让本次应答延迟到主机超时,
                                     * 而且 DMA 环只有 512 字节, 4Mbps 下
                                     * 这几十毫秒能灌进 20KB, 必然溢出丢包。 */
#endif              /* 主循环每圈喂狗 */
        {
        uint32_t p0 = prof_now(), p1, p2;
        #if APP_MODE_DEBUG
        /* 二进制配置帧和调试命令都走 USART2 调试口, 正式版不该有。
         * 正式版只保留 Dynamixel 2.0 协议 + 底层驱动 + 控制算法。 */
        /* ---- 下行解析: 二进制配置帧 或 单字符命令 ---- */
        {
            uint8_t fc, fl, fp[8], lg;
            uint8_t ev;

            while((ev = stream_poll_event(&lg, &fc, fp, &fl)) != 0u)
            {
                if(ev == 1u)                       /* 二进制帧 */
                {
                    g_dbg_frames++;
                    if(fc < 8u) { g_dbg_cmd[fc]++; }
                    switch(fc)
                    {
                        case CFG_MODE:    ctrl_set_mode(fp[0]); break;
                        case CFG_ENABLE:  ctrl_set_enable(fp[0]); break;
                        case CFG_REF:     ctrl_set_ref_ma((int16_t)((uint16_t)fp[0] | ((uint16_t)fp[1] << 8))); break;
                        case CFG_LIMIT:   ctrl_set_limit((uint16_t)((uint16_t)fp[0] | ((uint16_t)fp[1] << 8))); break;
                        case CFG_KP:      { float f; memcpy(&f, fp, 4); ctrl_set_gains(f, ctrl_ki()); } break;
                        case CFG_KI:      { float f; memcpy(&f, fp, 4); ctrl_set_gains(ctrl_kp(), f); } break;
                        default: break;
                    }
                    continue;
                }

                #if APP_MODE_DEBUG
                /* 单字符命令(S/X/M/B/1-4/+/-/0)和 # 文本命令都是调试期用的,
                 * 正式版不该让外部随便让电机转, 整块编译掉。 */
                /* ---- 文本命令(以 # 开头, 回车结束) ---- */
                if(s_incmd)
                {
                    /* 丢失换行时的自恢复: 又遇到 '#' 说明上一条不完整, 直接开始新命令 */
                    if(lg == '#') { s_cmdi = 0; s_cmdovf = 0; continue; }
                    if(lg == '\n' || lg == '\r')
                    {
                        s_cmdbuf[s_cmdi] = 0;
                        if(s_cmdi && !s_cmdovf) { handle_cmd(s_cmdbuf); }
                        else if(s_cmdovf) { g_cmd_bad++; }
                        s_cmdi = 0; s_incmd = 0; s_cmdovf = 0;
                    }
                    else if(s_cmdi < sizeof(s_cmdbuf) - 1u)
                    {
                        s_cmdbuf[s_cmdi++] = (char)lg;
                    }
                    else { s_cmdovf = 1; }       /* 超长行不执行, 防止截断值被当成有效参数 */
                    continue;
                }
                if(lg == '#') { s_incmd = 1; s_cmdi = 0; s_cmdovf = 0; continue; }
                if(lg == '\n' || lg == '\r') { continue; }

                /* 单字符命令 */
                cmd = lg;
        {
            switch(cmd)
            {
#if USE_TELEMETRY
                case 'S': streaming = 1; break;
                case 'X': streaming = 0; break;
#endif
                case 'M': if(ctrl_mode() != CTRL_MODE_DUTY) { break; }
                          auto_ramp = (uint8_t)!auto_ramp; break;
                case 'B': burst_req = 1; break;
                case '1': motor_set_freq(1);  break;
                case '2': motor_set_freq(5);  break;
                case '3': motor_set_freq(10); break;
                case '4': motor_set_freq(20); break;
                case '+':
                    if(ctrl_fault() || ctrl_mode() != CTRL_MODE_DUTY) { break; }
                    duty = (int16_t)(duty + MOTOR_MANUAL_STEP);
                    if(duty >  1000) { duty =  1000; }
                    auto_ramp = 0;
                    motor_set(duty);
                    break;
                case '-':
                    if(ctrl_fault() || ctrl_mode() != CTRL_MODE_DUTY) { break; }
                    duty = (int16_t)(duty - MOTOR_MANUAL_STEP);
                    if(duty < -1000) { duty = -1000; }
                    auto_ramp = 0;
                    motor_set(duty);
                    break;
                case '0':
                    if(ctrl_mode() != CTRL_MODE_DUTY) { break; }
                    duty = 0;
                    auto_ramp = 0;
                    motor_set(duty);
                    break;
                default: break;
            }
        }
                #endif  /* 单字符/文本命令仅调试版 */
        }   /* 结束 stream_poll_event 事件循环 */
        }   /* 结束下行解析块 */
        #endif  /* 下行解析(二进制配置帧+调试命令)仅调试版 */

        #if APP_MODE_DEBUG
        /* 扫频只用于调试分析, 正式版不需要, 省掉三套状态机空转 */
        /* ---- 扫频: 推进状态机 + 结果输出 ---- */
        ctrl_sweep_poll();
        ctrl_vsweep_poll();
        ctrl_psweep_poll();
#if APP_MODE_DEBUG
        /* 只有调试版跑 TTL 回环; 正式版这条会抢走 DXL 的 DMA 字节!
         * 4Mbps 下一个 PING 只 25us, 主循环一轮 ~1ms, PING 极可能落在
         * dxl_poll() 和这里之间而被 bus_echo_poll() 喂给错误的状态机 ——
         * 这就是 DXL 应答只有 8~30% 的根因。 */
        bus_echo_poll();
#endif
        {
            static uint8_t ps_printed = 0;
            g_dbg_swblock++;
            if(ctrl_psweep_done() && !ps_printed)
            {
                uint8_t si;
                ps_printed = 1;
                for(si = 0; si < PSW_NF; si++)
                {
                    /* 频率用 x10 编码, 上位机按 /10 解释 */
                    stream_send_sweep_point(si, ctrl_psw_f10(si),
                                            (int16_t)(ctrl_psw_gain(si) * 1000.0f),
                                            (int16_t)ctrl_psw_phase(si));
                    g_dbg_swsent++;
                }
            }
            if(!ctrl_psweep_done()) { ps_printed = 0; }
        }
        {
            static uint8_t vs_printed = 0;
            if(ctrl_vsweep_done() && !vs_printed)
            {
                uint8_t si;
                vs_printed = 1;
                for(si = 0; si < VSW_NF; si++)
                {
                    stream_send_sweep_point(si, ctrl_vsw_f(si),
                                            (int16_t)(ctrl_vsw_gain(si) * 1000.0f),
                                            (int16_t)ctrl_vsw_phase(si));
                }
            }
            if(!ctrl_vsweep_done()) { vs_printed = 0; }
        }
        {
            static uint8_t sw_printed = 0;
            if(ctrl_sweep_done() && !sw_printed)
            {
                uint8_t si;
                sw_printed = 1;
                uint8_t was_s = streaming;
                streaming = 0;                          /* 暂停常规遥测, 独占总线 */
                for(si = 0; si < SWEEP_NF; si++)        /* 走遥测, 不占调试串口 */
                {
                    stream_send_sweep_point(si, ctrl_sweep_f(si),
                                            (int16_t)(ctrl_sweep_gain(si) * 1000.0f),
                                            (int16_t)ctrl_sweep_phase(si));
                }
                streaming = was_s;
            }
            if(!ctrl_sweep_done()) { sw_printed = 0; }
        }

        #endif  /* 扫频块结束 */
        p1 = prof_now();
        g_pf[7] += PROF_DT(p0, p1);

        /* ---- 故障时强制输出归零 ---- */
        if(ctrl_fault() && duty != 0)
        {
            duty = 0;
            motor_coast();
        }

        #if APP_MODE_DEBUG
        /* 突发采集是诊断功能, 会阻塞约 80ms, 正式版不需要 */
        /* ---- 突发采集(诊断用, 会阻塞约 80ms) ---- */
        if(burst_req)
        {
            uint16_t bi;
            uint8_t  was = streaming;

            burst_req = 0;
            streaming = 0;                     /* 暂停常规遥测 */
            Delay_Ms(3);                       /* 等在途的遥测 DMA 块发完,
                                                * 否则与突发采集的 ADC DMA 抢占,
                                                * 会导致采样点被 0 覆盖(实测 6% 概率) */
            sens_burst_capture(g_burst, BURST_MAX);
            for(bi = 0; bi < BURST_MAX; bi++)
            {
                stream_send_burst_point(bi, g_burst[bi]);
                /* 每 32 帧留 1ms 空隙: CH343 的 FIFO 撑不住 12kB 连续突发,
                 * 不节流会丢帧(表现为突发波形里出现 0 值) */
                if((bi & 31u) == 31u) { Delay_Ms(1); }
            }
            streaming = was;
        }
        #endif  /* 突发采集 release 不需要 */

        /* ---- 1 ms 节拍 ---- */
        t = g_tim2_ticks;
        if(t == last_tick) { continue; }
        last_tick = t;
        ms++;

#if ENABLE_LED
        if((uint32_t)(ms - s_t_heart) >= 10000u)   /* 10000 tick x 50us = 500ms, 2Hz 心跳 */
        {
            s_t_heart = ms;
            led = (uint8_t)(!led);
            GPIO_WriteBit(LED_PORT, LED_PIN, led ? Bit_SET : Bit_RESET);
        }
#endif
#if !APP_MODE_DEBUG
        if((uint32_t)(ms - s_dbg_t0) >= 4000u)   /* 2 秒 */
        {
            s_dbg_t0 = ms;
#if DXL_DIAG
            {
        {
            { extern volatile uint16_t g_rd_addr, g_rd_len; extern volatile uint32_t g_rd_cnt;
              printf("[R]rd=%u addr=%u len=%u\r\n",
                     (unsigned)g_rd_cnt, (unsigned)g_rd_addr, (unsigned)g_rd_len); }
            printf("[S]rxb=%u f=%u tx=%u bad=%u\r\n",
                   (unsigned)dxl_rx_bytes(), (unsigned)g_log_n,
                   (unsigned)dxl_tx_sent(), (unsigned)dxl_bad_crc());

        }
        /* 帧明细会打乱输出, 只保留计数 */
      }
#endif
        }
#endif

        if((uint32_t)(ms - s_t_vbus) >= 200u)    /* 母线电压 100Hz */
        {
            s_t_vbus = ms;
            ctrl_set_vbus(read_vbus_mv());
        }

        if((uint32_t)(ms - s_t_temp) >= 2000u)   /* 温度 10Hz */
        {
            s_t_temp = ms;

            temp_raw = sens_temp_raw_avg(4);
            temp_x10 = (int16_t)(sens_temp_celsius(temp_raw) * 10.0f);
            g_temp_x10 = temp_x10;                 /* 供过温保护使用 */

            if(streaming)
            {
                stream_send_vbus((uint32_t)ctrl_vbus_mv(),
                                 (uint16_t)(ctrl_kff() * 1000.0f));
            }
        }

        #if APP_MODE_DEBUG
        /* PWM 直控和自动斜坡都靠调试命令触发, 正式版编译掉 */
        /* PWM 直接模式: 上位机设定的占空比 */
        if(g_duty_req_flag)
        {
            g_duty_req_flag = 0;
            if(ctrl_mode() == CTRL_MODE_DUTY && !ctrl_fault())
            {
                duty = g_duty_req;
                if(duty >  1000) { duty =  1000; }
                if(duty < -1000) { duty = -1000; }
                auto_ramp = 0;
                motor_set(duty);
                /* 【必须同步给 ctrl 层】
                 * ctrl_step() 在 DUTY 模式下每 100us 执行
                 *     if(s_mode==CTRL_MODE_DUTY && s_enabled) { d = s_goal_duty; }
                 *     motor_out(d);
                 * s_goal_duty 原本只由 dxl.c 的 ctrl_set_duty() 设置, 而 debug 版
                 * 不编译 dxl.c -> s_goal_duty 恒为 0 -> ISR 每 100us 把上面
                 * motor_set(duty) 覆盖回 0, 表现就是"PWM 直控电机不动、电流恒为 0"。
                 * 这里同步一份, ISR 就会输出同样的占空比。 */
                ctrl_set_duty(duty);
            }
        }

        if(auto_ramp && ((uint32_t)(ms - s_t_ramp) >= 20u))
        {
            s_t_ramp = ms;
            duty = (int16_t)(duty + duty_step);
            if(duty >= MOTOR_RAMP_MAX)  { duty = MOTOR_RAMP_MAX;  duty_step = -duty_step; }
            if(duty <= -MOTOR_RAMP_MAX) { duty = -MOTOR_RAMP_MAX; duty_step = -duty_step; }
            motor_set(duty);
        }
        #endif  /* PWM 直控/自动斜坡仅调试版 */

#if ENABLE_BUS_ECHO
        if(!streaming && ((uint32_t)(ms - s_t_echo) >= 500u))
        {
            s_t_echo = ms;
            uint8_t  eb[32];
            uint16_t en = bus_recv(eb, sizeof(eb), 5);
            if(en) { bus_send(eb, en); }
        }
#endif

        /* ---- 编码器读取 + 速度估计, 统一在 2 kHz ----
         * 编码器阻塞读要 ~5µs, 20kHz 下占 10% CPU; 降到 2kHz 后只占 1%.
         * PLL 本来就在 2kHz 更新, 所以对速度滤波没有任何影响。 */
        g_pf[3]++;
        /* 控制环(编码器/PLL/速度/位置)已移到 TIM3 中断里按固定 1kHz 执行,
         * 主循环只负责遥测。主循环的节拍受串口/USB/打印影响会抖动,
         * 放在这里会让 PLL 的采样间隔不稳定, 速度估计随之失真。 */
        /* 控制环(编码器/PLL/速度/位置)在 TIM3 中断里按固定 1kHz 执行。
         * 主循环只负责遥测和协议, 它要处理串口/命令, 迭代时间不确定。 */
        if(g_ctrl_tick != 0u)
        {
            g_ctrl_tick = 0u;
            if(g_enc_ok && streaming && ((uint32_t)(ms - s_t_vframe) >= 40u))
            {
            s_t_vframe = ms;
                stream_send_vel(g_vel_pll, g_vel_raw, g_vel_th,
                                (int16_t)(sens_pll_err() * 100.0f));
            }
        }

        p2 = prof_now();
        {
            uint16_t _d = PROF_DT(p1, p2);
            g_pf[4] += _d;
            if(_d > g_pf[5]) { g_pf[5] = _d; }
        }
        if(streaming)
        {
            /* 每个 tick 发一帧 -> 2 kHz(1Mbps 下 24kB/s, 占 24%) */
            {
                /* 两级滤波, 遥测分别上报:
                 *   滤波值 = 24 点幅值平均 + 一阶 IIR  (ctrl_fb_ma, 所有模式都更新)
                 *   原始值 = 24 点幅值平均(不做 IIR), 按驱动方向补符号
                 * 两者只差后级 IIR, 所以曲线形状一致、平滑程度不同。 */
                uint16_t adc;
                {
                    int32_t ma  = ctrl_fb_ma();
                    /* ma 是 mA, 先折回分流压降 mV(500mV/A -> 除以 2),
                     * 再反算 ADC 码; 四舍五入避免比原始值低 1 码 */
                    int32_t raw = (((ma + 3300) * 4095) + 3300) / 6600;
                    if(raw < 0)    { raw = 0; }
                    if(raw > 4095) { raw = 4095; }
                    adc = (uint16_t)raw;
                }
                uint32_t enc = g_enc_cache;        /* 2kHz 更新的缓存值 */

                /* 闭环模式(电流/速度/位置)都上报电流环的输出占空比; 只有 PWM 模式上报手动 duty */
                int16_t out_duty = (ctrl_mode() != CTRL_MODE_DUTY) ? ctrl_out() : duty;
                if(ctrl_fault()) { duty = 0; out_duty = 0; }
                /* seq 最高位用作故障标志 */
                /* 原始电流也按当前驱动方向带上符号(采样本身只有幅值), 
                 * 这样上位机的"原始值"和"滤波值"符号一致 */
                {
                    int32_t raw_mag = (int32_t)sens_cur_adc_avg();   /* 2048 + 24点平均幅值 */
                    int32_t raw_s   = 2048 + (raw_mag - 2048) * (int32_t)motor_dir();
                    if(raw_s < 0)    { raw_s = 0; }
                    if(raw_s > 4095) { raw_s = 4095; }
                    /* 主遥测帧降频到 1/4(约 4.9kHz)。
                     * 原来每圈都发 14 字节, 19.6kHz x 14 = 274kB/s, 占了
                     * 4Mbaud 链路的 68%, 2 块乒乓的 TX 缓冲几乎满负荷,
                     * 大帧(参数回传 45 字节)一进来就整块被丢。
                     * 4.9kHz 对示波器显示足够; 需要波形细节时用突发采集(462kHz)。 */
                    if((seq & 3u) == 0u)
                    {
                        stream_send_frame((uint8_t)((seq & 0x7Fu) | (ctrl_fault() ? 0x80u : 0u)),
                                          adc, (uint16_t)raw_s, sens_enc_angle(enc),
                                          out_duty, temp_x10);
                    }
                    seq++;

                    /* 目标值帧: 低频(100Hz)发一次, 用于上位机画目标线。
                     * 单独成帧而不是塞进主帧, 是因为主帧 20kHz x 18字节 = 89% 带宽太满。 */
                    g_pf_chk++;
                    if((uint32_t)(ms - s_t_pframe) >= 200u)
                    {
            s_t_pframe = ms;
            g_pf_sent++;
                        stream_send_target((uint16_t)(ctrl_pos_ref() * 100.0f + 0.5f),
                                           (int16_t)(ctrl_vel_ref() * 10.0f));

                        /* 参数回传: 让上位机确认下发的参数是否真的生效 */
                        {
                            int16_t pp[STREAM_PARAM_N];
                            pp[0]  = (int16_t)ctrl_pos_db();
                            pp[1]  = ctrl_pos_hold();
                            pp[2]  = (int16_t)ctrl_pos_hdir();
                            pp[3]  = (int16_t)(ctrl_pos_kp()   * 10.0f);
                            pp[4]  = (int16_t)(ctrl_pos_ki()   * 10.0f);
                            pp[5]  = (int16_t)(ctrl_pos_kd()   * 100.0f);
                            pp[6]  = (int16_t)ctrl_pos_vmax();
                            pp[7]  = (int16_t)(ctrl_pos_ilim() * 100.0f);
                            pp[8]  = (int16_t)ctrl_vel_kp();
                            pp[9]  = (int16_t)ctrl_vel_ki();
                            pp[10] = (int16_t)ctrl_vel_imax();
                            pp[11] = ctrl_pos_vgate();
                            pp[12] = ctrl_pos_igate();
                            pp[13] = ctrl_pos_ighyst();
                            pp[14] = (int16_t)(g_rx_bytes & 0x7FFFu);      /* 命令口收到的字节数(低15位, 循环) */
                            pp[15] = (int16_t)(g_cmd_ok & 0x7FFFu);        /* 成功执行的命令数(低15位) */
                            pp[16] = (int16_t)(ctrl_pos_prof_vel() * 10.0f);    /* 轨迹峰值转速 x10 rpm */
                            pp[17] = (int16_t)(ctrl_pos_prof_acc() * 10.0f);    /* 轨迹加速度 x10 rpm/s */
                            pp[18] = (int16_t)ctrl_pos_moving();                /* 1=运动中 */
                            pp[19] = (int16_t)(g_enc_bad  & 0x7FFFu);           /* 编码器 CRC 失败次数 */
                            pp[20] = (int16_t)(g_pf_sent & 0x7FFFu);            /* 参数帧发送次数 */
                            pp[21] = (int16_t)(ctrl_pos_kv() * 10000.0f);        /* 速度前馈 x10000 */
                            pp[22] = (int16_t)(ctrl_pos_ka() * 10000.0f);        /* 加速度前馈 x10000 */
                            pp[23] = (int16_t)(ctrl_vel_ilim() * 100.0f);       /* 速度环积分限幅比例 x100 */
                            pp[24] = (int16_t)(ctrl_cur_ilim() * 100.0f);       /* 电流环积分限幅比例 x100 */
                            /* ---- 以下为补全: 电流环/状态/估计器/通信诊断 ---- */
                            pp[25] = (int16_t)(ctrl_kp() * 1000.0f);            /* 电流环 Kp x1000 */
                            pp[26] = (int16_t)(ctrl_ki() * 10.0f);              /* 电流环 Ki x10 */
                            pp[27] = (int16_t)(ctrl_lpf() * 10000.0f);          /* 电流低通 alpha x10000 */
                            pp[28] = (int16_t)ctrl_limit();                     /* 电流环输出限幅(duty) */
                            pp[29] = ctrl_ref_ma();                             /* 电流给定 mA */
                            pp[30] = ctrl_duty();                               /* PWM 直接模式占空比 */
                            pp[31] = (int16_t)ctrl_mode();                      /* 当前模式 0~3 */
                            pp[32] = (int16_t)ctrl_enabled();                   /* 使能状态 */
                            pp[33] = (int16_t)ctrl_fault();                     /* 保护触发 */
                            pp[34] = (int16_t)(sens_pll_bw() * 10.0f);          /* 速度 PLL 带宽 Hz x10 */
                            pp[35] = (int16_t)(sens_vel_fc() * 10.0f);          /* 速度差分低通截止 Hz x10 */
                            pp[36] = (int16_t)(ctrl_vel_ref() * 10.0f);         /* 速度给定 rpm x10 */
                            pp[37] = (int16_t)(g_rx_drop & 0x7FFFu);            /* 环形缓冲丢弃字节数 */
                            pp[38] = (int16_t)(g_rx_ore  & 0x7FFFu);            /* USART2 溢出错误次数 */
                            pp[39] = (int16_t)(g_cmd_bad & 0x7FFFu);            /* 无法识别/超长的命令行数 */
                            pp[40] = (g_loop_max_ticks > 32767u) ? (int16_t)32767
                                                                  : (int16_t)g_loop_max_ticks;
                            pp[41] = (int16_t)(ctrl_pos_ref() * 10.0f);        /* 位置目标角度 deg x10 */
                            stream_send_params(pp, (uint8_t)STREAM_PARAM_N);
                        }
                    }
                }
            }
        }
        /* (已移除周期性 ASCII 状态打印) */
        }
    }
}
