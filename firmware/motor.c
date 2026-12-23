#include <string.h>
#include "debug.h"
#include "motor.h"
#include "app_config.h"

/* ======================= 电机驱动 AT8236 ======================= */
#define MOTOR_PORT   GPIOB
#define MOTOR_PIN_A  GPIO_Pin_0    /* TIM3_CH3 → INA */
#define MOTOR_PIN_B  GPIO_Pin_1    /* TIM3_CH4 → INB */

/* 运行时可改的 PWM 周期(ARR)与当前占空比, 用于频率诊断 */
static uint16_t s_arr  = MOTOR_PWM_ARR;
/* 最近一次非零驱动方向: +1 = IN1 给 PWM(正转), -1 = IN2 给 PWM(反转)。
 * 低边检流只测幅值, 电流的正负由这里决定。duty=0 时保持上次方向。 */
static volatile int8_t s_mdir = 1;
static int16_t  s_duty = 0;

void motor_init(void)
{
    GPIO_InitTypeDef        gpio = {0};
    TIM_TimeBaseInitTypeDef tb   = {0};
    TIM_OCInitTypeDef       oc   = {0};
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);

    gpio.GPIO_Pin   = MOTOR_PIN_A | MOTOR_PIN_B;
    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(MOTOR_PORT, &gpio);

    /* 中心对齐模式: 计数器 0→ARR→0 三角波
     * f_pwm = 96MHz / (2×(ARR+1)) = 96M/4800 = 20 kHz
     * 占空比分辨率 = ARR+1 = 2400 级
     * 优点: ON 脉冲天然以"谷底"为中心, OFF 间隙以"峰顶"为中心,
     *       所以固定的采样点永远落在区间中点, 不需要随占空比移动。 */
    tb.TIM_Prescaler     = 0;
    tb.TIM_Period        = MOTOR_PWM_ARR;
    s_arr = MOTOR_PWM_ARR;
    tb.TIM_ClockDivision = TIM_CKD_DIV1;
    tb.TIM_CounterMode   = TIM_CounterMode_CenterAligned1;
    /* 注: TIM3 是通用定时器, 没有重复计数器(RCR), 设了也无效(已实测).
     * 中心对齐下每周期产生两次更新, 所以在中断里用软件分频取"每周期一次" */
    TIM_TimeBaseInit(TIM3, &tb);

    oc.TIM_OCMode      = TIM_OCMode_PWM1;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_OCPolarity  = TIM_OCPolarity_High;
    oc.TIM_Pulse       = 0;
    TIM_OC3Init(TIM3, &oc);
    TIM_OC4Init(TIM3, &oc);

    TIM_OC3PreloadConfig(TIM3, TIM_OCPreload_Enable);
    TIM_OC4PreloadConfig(TIM3, TIM_OCPreload_Enable);

    /* 注: 早期方案打算用 TIM3 CH1 产生 ADC 硬件触发(CCR1 固定在谷底),
     *     后来改成"ADC 自由连续转换 + TIM3 中断窗口平均", 不需要硬件触发。
     *     所以 CH1 和 TRGO 都不配置, 也不占用引脚。 */

    TIM_ARRPreloadConfig(TIM3, ENABLE);

    /* 更新中断: 峰值 + 谷底各一次 -> 40kHz 进中断; 电流环在 ISR 内再 /4, 10kHz 执行 */
    TIM_ClearITPendingBit(TIM3, TIM_IT_Update);
    TIM_ITConfig(TIM3, TIM_IT_Update, ENABLE);
    {
        NVIC_InitTypeDef n = {0};
        n.NVIC_IRQChannel                   = TIM3_IRQn;
        n.NVIC_IRQChannelPreemptionPriority = 0;   /* 最高: 电流环节拍 */
        n.NVIC_IRQChannelSubPriority        = 0;
        n.NVIC_IRQChannelCmd                = ENABLE;
        NVIC_Init(&n);
    }

    TIM_Cmd(TIM3, ENABLE);
}

/* ---------------------------------------------------------------
 * 衰减模式选择:
 *   0 = 快衰减 coast (IN1=PWM, IN2=0; 关断段两个管子都关,
 *       电机经续流二极管回灌 VM, 看到 -V)
 *   1 = 慢衰减 brake (IN1=1 常高, IN2=1-D; 关断段两个下桥都导通,
 *       电机被短路, 看到 0V)
 *
 * 低边 ISEN 检流:
 *   快衰减 -> 导通段 +I, 续流段 -I, |x-2048| 平均 = 真实电流 ✅
 *   慢衰减 -> 导通段 +I, 刹车段桥内环流相消 = 0, 平均 = D×I ⚠️
 * --------------------------------------------------------------- */
/* 控制区间映射: 把输入的 0~1000 映射到实际 PWM 的 50%~100%
 *   快衰减下 V_avg = V*(2D-1), D=50% 是死区
 *   映射后控制量 0 -> 实际 50% (V_avg=0), 控制量 1000 -> 实际 100% (V_avg=+V)
 *   这一段是线性的, 增益 2V/1000, 没有死区, 环路可以调得更高 */

/* 零电流死区: |控制量| 小于这个值时直接关断桥(滑行)。
 * 映射把零点搬到了 50% 占空比, 环路在 0 附近的几码抖动会变成
 * "桥在 50% 一直开关" -> 电机绕组持续振动 -> 零电流时也有电流声。
 * 加死区后零电流彻底静音。 */

#define MOTOR_DECAY_BRAKE   1

int8_t motor_dir(void) { return s_mdir; }
int16_t motor_duty(void) { return s_duty; }
void motor_set(int16_t duty_pm)
{
    uint16_t p;

    if(duty_pm > 1000)  { duty_pm = 1000; }
    if(duty_pm < -1000) { duty_pm = -1000; }

    s_duty = duty_pm;
    /* 控制量 |-1000..1000| -> 驱动占比 0~100% (线性)
     * 慢衰减下没有 50% 死区, 占空比就是驱动占比, 母线平均电压 = D*VM。
     *
     * 控制量为 0 时 p=0 -> 两路都恒高 -> IN1=IN2=1 -> 桥进入【刹车】态
     * (两个下桥导通, 电机短路). 这是【使能状态下】输出 0 的期望行为:
     * 静止时电机被短路, 不会因反电动势或外力而自由转动.
     * 但扭矩关闭(Torque Enable=0、切模式、故障停机)时改用 motor_coast():
     * 两路 compare 清 0 -> IN1=IN2=0 -> 桥完全关断(高阻), 电机滑行. */
    /* 【用定点乘法替代 32 位整数除法】
     * 原式 duty*(ARR+1)/1000: RV32 无硬件除法, 每次约 100~150 周期,
     * 而本函数每 100us 就被电流环调用一次。
     *   1/1000 ≈ 33/32768 (误差 0.7%, 对占空比精度影响 < 1 个计数)
     *   p = (duty * (ARR+1) * 33) >> 15
     * duty<=1000, ARR+1<=3600 -> 乘积 <= 1.19e8, 在 int32 范围内。 */
    if(duty_pm < 0) { p = (uint16_t)(((uint32_t)(-duty_pm) * (uint32_t)(s_arr + 1) * 33u) >> 15); }
    else            { p = (uint16_t)(((uint32_t)duty_pm    * (uint32_t)(s_arr + 1) * 33u) >> 15); }

    if(p > s_arr) { p = s_arr; }

    /* 【慢衰减 / 刹车 brake】AT8236 真值表:
     *   IN1=PWM, IN2=0 -> 正转;  IN1=0, IN2=PWM -> 反转;  IN1=IN2=1 -> 刹车
     *
     * 慢衰减的实现: 一路恒高, 另一路给反相 PWM
     *   正向: IN1 恒 1, IN2 = ARR-p  ->  IN2 高时是刹车, IN2 低时是正向驱动
     *   反向: IN1 = ARR-p, IN2 恒 1
     * 驱动占比 = p/ARR, 电机两端平均电压 = (p/ARR) * VM, 线性无死区。
     *
     * 【电流检测: 低边 ISEN 测到的是"母线电流"】
     *   驱动段: 电流 电源 -> 上桥 -> 电机 -> 下桥 -> ISEN -> R2 -> GND   测得 I
     *   刹车段: 电流在两个下桥之间环流, 在 ISEN 节点相消              测得 0
     *   所以一整周期 |x-2048| 的平均值 = D*I, 正是母线平均电流。
     *   电流环直接以这个母线电流做反馈, 不需要任何占空比补偿。
     *   (代价: 力矩 = Kt*电机电流 = Kt*母线电流/D, 非严格线性;
     *    对舵机的位置/速度环而言, 电流环主要用于限幅和负载感知, 够用。)
     *
     * 选慢衰减的理由: 小电流时占空比可以很低, 不需要 50% 开关,
     * 没有"跳 0"噪声, 波形干净。
     */
#if MOTOR_DECAY_BRAKE
    /* 慢衰减: 一路恒高, 另一路给反相 PWM */
    if(duty_pm >= 0)
    {
        TIM_SetCompare3(TIM3, s_arr);
        TIM_SetCompare4(TIM3, (uint16_t)(s_arr - p));
        if(duty_pm > 0) { s_mdir =  1; }
    }
    else
    {
        TIM_SetCompare3(TIM3, (uint16_t)(s_arr - p));
        TIM_SetCompare4(TIM3, s_arr);
        s_mdir = -1;
    }
#else
    /* 快衰减: 一路 PWM, 另一路恒 0 */
    if(duty_pm >= 0)
    {
        TIM_SetCompare3(TIM3, p);
        TIM_SetCompare4(TIM3, 0);
        if(duty_pm > 0) { s_mdir =  1; }
    }
    else
    {
        TIM_SetCompare3(TIM3, 0);
        TIM_SetCompare4(TIM3, p);
        s_mdir = -1;
    }
#endif

    /* 采样点由中心对齐模式自动保证: CCR1 是固定常量(MOTOR_TRIG_CCR),
     * OC1REF 每周期在谷底(ON 脉冲正中心)产生一次上升沿触发 ADC,
     * 与当前占空比无关。 */
}

/* 关断全桥(滑行/高阻): 两路输入均为 0。
 * 注意与 motor_set(0) 的区别:
 *   慢衰减配置下 motor_set(0) 得到 IN1=IN2=1(刹车, 绕组短路);
 *   motor_coast() 直接把两路 compare 清 0, IN1=IN2=0, 桥臂全部关断.
 * 只在力矩关闭状态调用, 使能状态下的零输出仍保持刹车/保持能力。 */
void motor_coast(void)
{
    s_duty = 0;
    TIM_SetCompare3(TIM3, 0);
    TIM_SetCompare4(TIM3, 0);
}

/* ======================= 电流检测 INA181 =======================
 * 检流电阻 R2 = 25mΩ (原理图 V0.1 改版), INA181 增益 20
 *   Vout = 1.65V + 20 * I * 0.025Ω = 1.65V + 0.5 V/A
 *   量程约 ±3.3A (受 INA181 输出摆幅限制, 实际约 ±3A)
 *
 * !!! 注意: 检流点在 AT8236 的 ISEN 脚(低边回流) !!!
 * 低边检流测到的是"下桥臂电流", 它和 PWM 相位强相关:
 *   - 导通段(OUT1=H,OUT2=L): 下桥臂电流 = 电机电流, 符号 = 驱动方向
 *   - 续流段(两下桥导通/同步整流): 电流在桥内环流, ISEN 上的电流
 *     是两个下桥电流之差, 可能是 0 甚至反向
 * 所以:
 *   1) 采样点必须落在"导通段中点", 否则读到的是续流电流, 符号/幅值都不对
 *   2) 电流符号要结合当前驱动方向(占空比正负)来解释
 * ============================================================== */
#define INA_VREF_MV   1650.0f
#define INA_V_PER_A   500.0f      /* mV / A: 20 × 25mΩ = 0.5V/A */

float motor_current_a(uint16_t adc_raw)
{
    float mv = (float)adc_raw * 3300.0f / 4095.0f;

    /* 传进来的是"电流幅值"(ADC 域 >= 2048), 结果恒为正。
     * 低边检流(AT8236 ISEN)在导通段/续流段符号相反, 但幅值都等于
     * 电机电流, 所以先取幅值再平均(见 sens_cur_avg_isr)。
     * 电流的正负不在这里判断 —— 由 IN1/IN2 哪一路给 PWM 决定,
     * 即 motor_set() 里 duty 的符号。 */
    return (mv - INA_VREF_MV) / INA_V_PER_A;
}

/* ======================= 心跳指示灯 (PA8) ======================= */
void led_set(uint8_t on)
{
    GPIO_WriteBit(LED_PORT, LED_PIN, on ? Bit_SET : Bit_RESET);
}

/* ======================= TTL 总线(半双工) ======================= */
#define BUS_PORT   GPIOB
#define BUS_DIR    GPIO_Pin_11    /* UART_DIR: 1=发送, 0=接收 */

static void bus_dir_tx(void) { GPIO_SetBits(BUS_PORT, BUS_DIR); }
static void bus_dir_rx(void) { GPIO_ResetBits(BUS_PORT, BUS_DIR); }

static void bus_hw_init(uint32_t baud)
{
    USART_InitTypeDef us = {0};

    us.USART_BaudRate            = baud;
    us.USART_WordLength          = USART_WordLength_8b;
    us.USART_StopBits            = USART_StopBits_1;
    us.USART_Parity              = USART_Parity_No;
    us.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    us.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &us);
}

void bus_init(uint32_t baud)
{
    GPIO_InitTypeDef gpio = {0};

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB |
                           RCC_APB2Periph_USART1, ENABLE);

    /* PB11 = UART_DIR: 先把输出锁存器置低，再使能为输出，保证上电后
     * 默认处于接收态。从站空闲时绝不能主动驱动 5V 总线；只有发送
     * 函数(bus_send、bus_dma_start 等)在真正发送前才临时切 TX。 */
    bus_dir_rx();
    gpio.GPIO_Pin   = BUS_DIR;
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BUS_PORT, &gpio);

    /* PA9 = USART1_TX, 半双工模式下同一根线兼作接收 */
    gpio.GPIO_Pin   = GPIO_Pin_9;
    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    bus_hw_init(baud);
    USART_HalfDuplexCmd(USART1, ENABLE);
    USART_Cmd(USART1, ENABLE);
}

void bus_set_baud(uint32_t baud)
{
    USART_Cmd(USART1, DISABLE);
    bus_hw_init(baud);
    USART_Cmd(USART1, ENABLE);
}

/* 从站应答专用: 和总线回环测试完全一致的发送序列。
 * 关键区别是 bus_send_raw() 末尾有 Delay_Us(10), 等收发器方向稳定后才切回接收;
 * 直接用 bus_send() 会在 TC 后立刻切 DIR, 最后一字节还在传输途中就被截断,
 * 实测应答成功率只有 15%。
 * bus_dir_rx() 调两次 + 恢复 RE, 同样是照抄回环测试的做法。 */
void bus_send_and_rx(const uint8_t *buf, uint16_t len)
{
    bus_send_raw(buf, len);
    bus_dir_rx();
    bus_dir_rx();
    USART1->CTLR1 |= (1u << 2);      /* 恢复 RE(接收使能) */
}

/* 从站应答: 逐字节照抄回环测试 bt_handle_frame() 的完整序列 */
#define BT_RING 512
static uint8_t  s_bt_dma[BT_RING];           /* DMA 环形缓冲 */
static volatile uint16_t s_bt_rd = 0;        /* 主循环读指针 */

void bus_send_slave_reply(const uint8_t *buf, uint16_t len)
{
    uint16_t g;

    /* 发送前先关掉接收器(RE=0)。
     * 半双工总线上我们发出去的字节会被自己收到, 原来的做法是发完之后把
     * DMA 读指针直接跳到写指针来"丢弃回显":
     *     s_bt_rd = (BT_RING - DMA_GetCurrDataCounter(DMA1_Channel5)) % BT_RING;
     * 但这行会把这期间收到的【所有】字节都丢掉 —— 主站(Wizard)是流水线式的,
     * 它经常在我们还在发送时就发来下一个请求, 那个请求于是被静默丢弃,
     * 主机等不到应答就报 COMM_RX_TIMEOUT(-3001)。
     * 改成发送期间不接收: 根本不会产生回显, 也就无需丢弃任何字节。 */
    USART1->CTLR1 &= ~(1u << 2);          /* RE = 0, 关接收 */

    bus_send_raw(buf, len);

    /* 等最后一个字节完全移出后再切方向并恢复接收 */
    /* 【立刻恢复接收, 不要延时】
     * 原来这里 bus_dir_rx() 之后又 Delay_Us(20) 才开 RE, 加上
     * bus_send_raw() 里 TC 后的 Delay_Us(10), 一共约 30us 完全收不到东西。
     * 4Mbps 下 30us = 15 个字节 —— 正好覆盖下一条请求的整个帧头:
     * 主机收完应答立刻发下一条时, 请求就落在盲窗里被丢掉,
     * 表现为主机报 COMM_RX_TIMEOUT(-3001)(Wizard 连续拖动时频繁出现)。
     * SN74LVC1T45 的 DIR 建立时间是 ns 级, 20us 的等待毫无必要。
     * 这里改为: 切方向后立即开接收, 盲窗缩短到 1~2us(几个位时间)。
     * 发送期间产生的自身回显靠 RE=0 屏蔽, 不受影响。 */
    bus_dir_rx();
    /* 【DIR 切换稳定延时: 约 400ns】
     * SN74LVC1T45 数据手册(VCCB=3.3V):
     *   tPHZ = 10.3ns max, tPLZ = 8.4ns max   (DIR -> B 关断)
     *   tPZH = 19ns,  tPZL = 24.1ns (max, 计算值)  (DIR -> B 使能)
     *   tpd  = 8.3ns max
     * 最坏情况约 25ns; 4Mbps 一个位是 250ns。
     * 所以取 ~400ns: 对器件规格有 16 倍裕量, 又只占 1.6 个位时间。
     * (原来这里 Delay_Us(20) = 800 倍裕量, 白白制造了 20us 的接收盲窗,
     *  4Mbps 下等于 10 个字节, 足以吞掉主站下一条请求的帧头。) */
    {
        volatile uint32_t dly = 20u;      /* 48MHz 下每次循环约 20ns -> 约 400ns */
        while(dly != 0u) { dly--; }
    }
    USART1->CTLR1 |= (1u << 2);           /* RE = 1, 开接收 */

    /* 清掉可能残留的 RXNE(极少, 正常不会有) */
    g = 0;
    while((USART1->STATR & 0x0020u) && g++ < 8u) { (void)USART1->DATAR; }
}

void bus_send(const uint8_t *buf, uint16_t len)
{
    uint16_t i;

    bus_dir_tx();                       /* DIR=1: A→B */
    Delay_Us(20);

    for(i = 0; i < len; i++)
    {
        uint32_t g = 200000u;
        while(USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET)
        {
            if(--g == 0u) { break; }
        }
        USART_SendData(USART1, buf[i]);
    }
    uint32_t g = 200000u;
    while(USART_GetFlagStatus(USART1, USART_FLAG_TC) == RESET)
    {
        if(--g == 0u) { break; }
    }

    bus_dir_rx();                       /* 立刻转为接收 */
}

/* 只发不收: 保持 DIR=发送态, 用于高速遥测流(半双工总线上此时不能收) */
/* ---------------- USART1 TX DMA(非阻塞) ---------------- */
void bus_dma_init(void)
{
    DMA_InitTypeDef d = {0};

    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);

    DMA_DeInit(DMA1_Channel4);
    d.DMA_PeripheralBaseAddr = (uint32_t)(&USART1->DATAR);
    d.DMA_MemoryBaseAddr     = 0;
    d.DMA_DIR                = DMA_DIR_PeripheralDST;
    d.DMA_BufferSize         = 0;
    d.DMA_PeripheralInc      = DMA_PeripheralInc_Disable;
    d.DMA_MemoryInc          = DMA_MemoryInc_Enable;
    d.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
    d.DMA_MemoryDataSize     = DMA_MemoryDataSize_Byte;
    d.DMA_Mode               = DMA_Mode_Normal;
    d.DMA_Priority           = DMA_Priority_VeryHigh;
    d.DMA_M2M                = DMA_M2M_Disable;
    DMA_Init(DMA1_Channel4, &d);

    USART_DMACmd(USART1, USART_DMAReq_Tx, ENABLE);

    DMA_ClearFlag(DMA1_FLAG_TC4);
    DMA_ITConfig(DMA1_Channel4, DMA_IT_TC, ENABLE);
}

/* 启动一次 DMA 发送(调用前须确认不忙) */
void bus_dma_start(const uint8_t *buf, uint16_t len)
{
    bus_dir_tx();
    DMA_Cmd(DMA1_Channel4, DISABLE);
    DMA1_Channel4->CNTR  = len;
    DMA1_Channel4->MADDR = (uint32_t)buf;
    DMA_ClearFlag(DMA1_FLAG_TC4);
    DMA_Cmd(DMA1_Channel4, ENABLE);
}

void bus_send_raw(const uint8_t *buf, uint16_t len)
{
    uint16_t i;

    bus_dir_tx();
    Delay_Us(20);            /* 等 SN74LVC1T45 方向建立, 否则第一个字节丢失 */

    for(i = 0; i < len; i++)
    {
        uint32_t g = 200000u;
        while(USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET)
        {
            if(--g == 0u) { break; }
        }
        USART_SendData(USART1, buf[i]);
    }
    /* 必须等最后一个字节完全移出(TC)才能返回, 否则外层立刻切 DIR
     * 会让收发器在最后一字节传输途中关闭, 造成截断 */
    uint32_t g = 200000u;
    while(USART_GetFlagStatus(USART1, USART_FLAG_TC) == RESET)
    {
        if(--g == 0u) { break; }
    }
    /* TC 已置位 = 最后一字节完全移出, 不需要额外延时;
     * 原来的 Delay_Us(10) 会让接收盲窗再扩大 10us(=5 字节 @4Mbps)。 */
}

uint16_t bus_recv(uint8_t *buf, uint16_t maxlen, uint32_t timeout_ms)
{
    uint16_t n = 0;
    uint32_t waited = 0;
    uint32_t since_last = 0;          /* 距上一字节的时间, 用于判帧尾 */

    bus_dir_rx();

    while(waited < (timeout_ms * 1000u))
    {
        if(USART_GetFlagStatus(USART1, USART_FLAG_RXNE) != RESET)
        {
            if(n < maxlen)
            {
                buf[n++] = (uint8_t)USART_ReceiveData(USART1);
            }
            else
            {
                (void)USART_ReceiveData(USART1);
            }
            since_last = 0;
        }
        else
        {
            /* 1Mbps 下字节间隔仅 10us, 必须紧轮询, 延时过大会溢出丢字节 */
            Delay_Us(1);
            waited     += 1;
            since_last += 1;

            /* 收到过数据后, 连续 2ms 无新字节才认为一帧结束 */
            if((n > 0u) && (since_last > 2000u)) { break; }
        }
    }
    return n;
}

/* ---- Dynamixel 组包 ---- */
static uint8_t dxl_checksum1(const uint8_t *d, uint16_t n)   /* 协议 1.0 */
{
    uint16_t s = 0;
    uint16_t i;

    for(i = 0; i < n; i++) { s += d[i]; }
    return (uint8_t)(~s & 0xFF);
}

static uint16_t dxl_crc16(const uint8_t *d, uint16_t n)      /* 协议 2.0 */
{
    uint16_t crc = 0xFFFF;
    uint16_t i;
    int b;

    for(i = 0; i < n; i++)
    {
        crc ^= d[i];
        for(b = 0; b < 8; b++)
        {
            if(crc & 1u) { crc = (uint16_t)((crc >> 1) ^ 0xA001u); }
            else         { crc = (uint16_t)(crc >> 1); }
        }
    }
    return crc;
}

uint16_t bus_ping(uint8_t id, uint8_t proto, uint8_t *resp, uint16_t maxlen)
{
    uint8_t  pkt[12];
    uint16_t n = 0;
    uint16_t crc;

    if(proto == 1)
    {
        pkt[n++] = 0xFF; pkt[n++] = 0xFF;
        pkt[n++] = id;   pkt[n++] = 2;      /* LEN = 参数数 + 2 */
        pkt[n++] = 0x01;                     /* INST_PING */
        {
            uint8_t cs = dxl_checksum1(&pkt[2], (uint16_t)(n - 2));
            pkt[n++] = cs;
        }
    }
    else
    {
        pkt[n++] = 0xFF; pkt[n++] = 0xFF; pkt[n++] = 0xFD; pkt[n++] = 0x00;
        pkt[n++] = id;   pkt[n++] = 3;       /* LEN = 3 (ID+LEN+INST) */
        pkt[n++] = 0x01;                      /* INST_PING */
        crc = dxl_crc16(&pkt[4], (uint16_t)(n - 4));
        pkt[n++] = (uint8_t)(crc & 0xFF);
        pkt[n++] = (uint8_t)(crc >> 8);
    }

    bus_send(pkt, n);
    return bus_recv(resp, maxlen, 20);
}

/* 运行时修改 PWM 频率: khz = 1/5/10/20, 保持当前占空比 */
void motor_set_freq(uint16_t khz)
{
    uint32_t arr;

    if(khz < 1u) { khz = 1u; }
    arr = (SystemCoreClock / 1000u) / (2u * khz);   /* 中心对齐: f = clk/(2*(ARR+1)) */
    if(arr < 100u)     { arr = 100u; }        /* 分辨率下限 */
    if(arr > 65535u)   { arr = 65535u; }
    s_arr = (uint16_t)(arr - 1u);

    TIM_SetAutoreload(TIM3, s_arr);           /* ARR 预装载, 下次更新生效 */
    TIM_SetCompare3(TIM3, 0);
    TIM_SetCompare4(TIM3, 0);
    motor_set(s_duty);                    /* 按新 ARR 重新换算并施加 */
}


/* ================= TTL 总线压测回环(Dynamixel 2.0 风格) =================
 * MCU 只做三件事: 按长度收满一帧 -> CRC-16 校验 -> 延时后原样回发。
 * 统计全部由上位机完成。
 */
#define BT_MAXLEN   200
#define BT_HDR      0x00FDFFFFu     /* FF FF FD 00 经 (hdr>>8)|(b<<24) 后为 0x00FDFFFF */

static volatile uint8_t  s_bt_echo  = 0;      /* 回环模式开关 */
static volatile uint16_t s_bt_rdt   = 0;      /* 回传延迟 x2us */
volatile uint32_t g_bt_rx = 0, g_bt_tx = 0, g_bt_bad = 0, g_bt_bytes = 0, g_bt_isr = 0, g_bt_idle = 0;
volatile uint8_t  g_bt_noecho = 0;
volatile uint32_t g_bt_fps = 0;
volatile uint32_t g_bt_ore = 0;               /* 回发速率上限(帧/秒), 0=不限 */

static uint8_t  s_bt_fr[256];                /* 帧装配 */
static uint16_t s_bt_fi = 0;
static uint32_t s_bt_hdr = 0;
static uint8_t  s_bt_st = 0;                 /* 0=找头 1=ID 2=LEN_L 3=LEN_H 4=本体 */
static uint16_t s_bt_need = 0;
static volatile uint8_t  s_bt_frame_xy  = 0;  /* 帧就绪 */
static volatile uint16_t s_bt_frame_len = 0;

void bus_echo_enable(uint8_t en)
{
    s_bt_echo = en;
    g_bt_rx = 0; g_bt_tx = 0; g_bt_bad = 0; g_bt_idle = 0; g_bt_ore = 0;
    s_bt_frame_xy = 0;
    s_bt_hdr = 0; s_bt_st = 0; s_bt_fi = 0;
    bus_dir_rx();

    if(en)
    {
        NVIC_InitTypeDef nv = {0};
        /* 压测期间让串口 IDLE 中断能抢占 20kHz ADC DMA, 处理更及时 */
        NVIC_SetPriority(DMA1_Channel1_IRQn, 1);
        NVIC_SetPriority(DMA1_Channel4_IRQn, 1);
        NVIC_SetPriority(USART1_IRQn, 0);
        bus_dma_rx_start();                         /* 环形 DMA 持续搬运 */
        USART_ITConfig(USART1, USART_IT_IDLE, ENABLE);  /* 总线空闲中断 */
        nv.NVIC_IRQChannel = USART1_IRQn;
        nv.NVIC_IRQChannelPreemptionPriority = 0;
        nv.NVIC_IRQChannelSubPriority = 0;
        nv.NVIC_IRQChannelCmd = ENABLE;
        NVIC_Init(&nv);
    }
    else
    {
        USART_ITConfig(USART1, USART_IT_IDLE, DISABLE);
        USART_DMACmd(USART1, USART_DMAReq_Rx, DISABLE);
        DMA_Cmd(DMA1_Channel5, DISABLE);
        NVIC_SetPriority(DMA1_Channel1_IRQn, 0);        /* 恢复正常优先级 */
        NVIC_SetPriority(DMA1_Channel4_IRQn, 0);
    }
}

void bus_set_rdt(uint16_t v)     { s_bt_rdt = (v > 255u) ? 255u : v; }
void bus_set_fps(uint32_t v)     { g_bt_fps = (v > 100000u) ? 100000u : v; }
uint8_t bus_echo_on(void)        { return s_bt_echo; }

/* CRC-16/CCITT-FALSE (Dynamixel 2.0) */
static uint16_t bt_crc16(const uint8_t *p, uint16_t n)
{
    uint16_t crc = 0xFFFFu;
    uint16_t i, b;
    for(i = 0; i < n; i++)
    {
        crc ^= (uint16_t)p[i] << 8;
        for(b = 0; b < 8u; b++)
        {
            crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

/* ---------- USART1 接收: DMA + IDLE ---------- */

/* 把总线切到"从站模式": 确认接收态 + 启动环形 RX DMA。
 * bus_init() 上电默认就是接收态；从站平时一直听, 要回包时才由发送
 * 函数短暂切到 TX，发送完成后切回接收。
 */
void bus_set_slave_mode(void)
{
    bus_dir_rx();
    bus_dma_rx_start();
}

void bus_dma_rx_start(void)
{
    DMA_InitTypeDef dma = {0};

    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);

    dma.DMA_PeripheralBaseAddr = (uint32_t)(&USART1->DATAR);
    dma.DMA_MemoryBaseAddr     = (uint32_t)s_bt_dma;
    dma.DMA_DIR                = DMA_DIR_PeripheralSRC;
    dma.DMA_BufferSize         = BT_RING;
    dma.DMA_PeripheralInc      = DMA_PeripheralInc_Disable;
    dma.DMA_MemoryInc          = DMA_MemoryInc_Enable;
    dma.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
    dma.DMA_MemoryDataSize     = DMA_MemoryDataSize_Byte;
    dma.DMA_Mode               = DMA_Mode_Circular;    /* 环形, 永不停止 */
    dma.DMA_Priority           = DMA_Priority_VeryHigh;
    dma.DMA_M2M                = DMA_M2M_Disable;

    /* 关键: 通道使能时 CNTR/MADDR 是只读的, 必须先停再初始化,
     * 否则重复 #BUST=1 时 DMA 不会复位, 读指针和写指针错位 */
    DMA_Cmd(DMA1_Channel5, DISABLE);
    DMA_Init(DMA1_Channel5, &dma);
    DMA1_Channel5->MADDR = (uint32_t)s_bt_dma;
    DMA_SetCurrDataCounter(DMA1_Channel5, BT_RING);

    s_bt_rd  = 0;
    s_bt_st  = 0;
    s_bt_fi  = 0;
    s_bt_hdr = 0;

    DMA_Cmd(DMA1_Channel5, ENABLE);
    USART_DMACmd(USART1, USART_DMAReq_Rx, ENABLE);
}

/* 主循环每圈调用: 扫 DMA 环形缓冲的增量字节, 喂字节状态机 */
/* 字节状态机: DMA 扫描模式和 RXNE 中断模式共用 */
void bus_rx_byte(uint8_t b)
{
    switch(s_bt_st)
    {
    case 0:
        s_bt_hdr = (s_bt_hdr >> 8) | ((uint32_t)b << 24);
        if(s_bt_hdr == BT_HDR)
        {
            s_bt_fr[0]=0xFF; s_bt_fr[1]=0xFF; s_bt_fr[2]=0xFD; s_bt_fr[3]=0x00;
            s_bt_fi = 4; s_bt_st = 1;
        }
        break;
    case 1: s_bt_fr[4] = b; s_bt_st = 2; break;
    case 2: s_bt_fr[5] = b; s_bt_st = 3; break;
    case 3:
        s_bt_fr[6] = b;
        s_bt_need = (uint16_t)s_bt_fr[5] | ((uint16_t)b << 8);
        s_bt_need += 7u;
        if(s_bt_need < 10u || s_bt_need > 240u) { s_bt_st = 0; break; }
        s_bt_fi = 7; s_bt_st = 4;
        break;
    case 4:
        s_bt_fr[s_bt_fi++] = b;
        if(s_bt_fi >= s_bt_need)
        {
            s_bt_st = 0;
            g_bt_bytes += s_bt_need;
            if(s_bt_fr[4] == 0xFE)
            {
                g_bt_rx++;
                s_bt_frame_len   = s_bt_need;
                s_bt_frame_xy    = 1;      /* 交给主循环校验+回发 */
            }
        }
        break;
    }
}

/* 主循环: 有完整帧就校验并回发 */
static void bt_handle_frame(void)
{
    uint16_t need, crc, rxc, g;

    if(!s_bt_frame_xy) { return; }
    need = s_bt_frame_len;
    s_bt_frame_xy = 0;

    crc = bt_crc16(&s_bt_fr[4], (uint16_t)(need - 6u));
    rxc = (uint16_t)s_bt_fr[need-2] | ((uint16_t)s_bt_fr[need-1] << 8);
    if(crc != rxc) { g_bt_bad++; return; }
    if(g_bt_noecho) { return; }

    bus_send_raw(s_bt_fr, need);
    bus_dir_rx();
    Delay_Us(20);
    USART1->CTLR1 |= (1u << 2);            /* RE=1 */

    /* 清掉发送期间半双工自收的字节, 并复位状态机 */
    g = 0;
    while((USART1->STATR & 0x0020u) && g++ < 8u) { (void)USART1->DATAR; }
    s_bt_hdr = 0; s_bt_st = 0; s_bt_fi = 0;
    s_bt_rd  = (uint16_t)(BT_RING - DMA_GetCurrDataCounter(DMA1_Channel5)) % BT_RING;
    g_bt_tx++;

    if(g_bt_fps > 0u)                      /* 速率上限 */
    {
        uint32_t us = 1000000u / g_bt_fps;
        if(us >= 1000u) { Delay_Ms((uint32_t)(us / 1000u)); }
        else if(us > 0u) { Delay_Us((uint32_t)us); }
    }
}


/* IDLE 中断里调用: 把 DMA 环形缓冲的增量字节喂给状态机(及时) */
/* 取出一个待处理字节(不喂内部状态机), 供 dxl 从站使用。
 * 返回 0 = 环里没有新字节; 1 = *c 有效 */
uint8_t bus_drain_byte(uint8_t *c)
{
    uint16_t wr = (uint16_t)(BT_RING - DMA_GetCurrDataCounter(DMA1_Channel5)) % BT_RING;
    if(s_bt_rd == wr) { return 0u; }
    *c = s_bt_dma[s_bt_rd];
    s_bt_rd = (uint16_t)((s_bt_rd + 1u) % BT_RING);
    return 1u;
}

/* 主循环专用: 排空 DMA 环喂给 dxl_rx_byte, 期间关 IDLE 中断。
 * 完全对应回环测试 bus_echo_poll 的做法, 防止 ISR 同时改 s_bt_rd。 */
/* 显式开关 USART1 IDLE 中断, 供上层构造临界区 */
void bus_idle_irq(uint8_t en)
{
    USART_ITConfig(USART1, USART_IT_IDLE, en ? ENABLE : DISABLE);
}

/* 排空 DMA 环但【不】改变 IDLE 中断开关 —— 调用者必须已经在临界区内。
 * 原来的 bus_drain_dxl() 排完就立刻重新打开中断, 于是 ISR 可以在主循环
 * 还在消费接收队列时并发入队, 导致 head/cnt 被并发修改、读到半写入的帧。
 * 实测后果: 偶发发出 LEN=235 的畸形应答(Wizard 直接丢弃, 表现成 Rx 不亮)。 */
void bus_drain_dxl_nolock(void)
{
    extern void dxl_rx_byte(uint8_t c);
    uint16_t wr, guard = 0;

    wr = (uint16_t)(BT_RING - DMA_GetCurrDataCounter(DMA1_Channel5)) % BT_RING;
    while(s_bt_rd != wr && guard++ < BT_RING)
    {
        uint8_t b = s_bt_dma[s_bt_rd];
        s_bt_rd = (uint16_t)((s_bt_rd + 1u) % BT_RING);
        dxl_rx_byte(b);
    }
}

void bus_drain_dxl(void)
{
    extern void dxl_rx_byte(uint8_t c);
    uint16_t wr, guard = 0;
    wr = (uint16_t)(BT_RING - DMA_GetCurrDataCounter(DMA1_Channel5)) % BT_RING;
    if(s_bt_rd == wr) { return; }
    USART_ITConfig(USART1, USART_IT_IDLE, DISABLE);
    while(s_bt_rd != wr && guard++ < BT_RING)
    {
        uint8_t b = s_bt_dma[s_bt_rd];
        s_bt_rd = (uint16_t)((s_bt_rd + 1u) % BT_RING);
        dxl_rx_byte(b);
    }
    USART_ITConfig(USART1, USART_IT_IDLE, ENABLE);
}

void bus_idle_drain(void)
{
    uint16_t wr, guard = 0;

    wr = (uint16_t)(BT_RING - DMA_GetCurrDataCounter(DMA1_Channel5)) % BT_RING;
    while(s_bt_rd != wr && guard++ < BT_RING)
    {
        uint8_t b = s_bt_dma[s_bt_rd];
        s_bt_rd = (uint16_t)((s_bt_rd + 1u) % BT_RING);
        bus_rx_byte(b);
    }
}

void bus_echo_poll(void)
{
    uint16_t wr, guard = 0;

    /* 备份排空: ISR 已在 IDLE 时排空, 这里兜底(防 ISR 被更高中断延迟).
     * 关 IDLE 中断避免与 ISR 同时改 s_bt_rd; 无新数据时只做一次比较. */
    wr = (uint16_t)(BT_RING - DMA_GetCurrDataCounter(DMA1_Channel5)) % BT_RING;
    if(s_bt_rd != wr)
    {
        USART_ITConfig(USART1, USART_IT_IDLE, DISABLE);
        while(s_bt_rd != wr && guard++ < BT_RING)
        {
            uint8_t b = s_bt_dma[s_bt_rd];
            s_bt_rd = (uint16_t)((s_bt_rd + 1u) % BT_RING);
            bus_rx_byte(b);
        }
        USART_ITConfig(USART1, USART_IT_IDLE, ENABLE);
    }
    bt_handle_frame();
}



/* 诊断用: 主动发一帧固定图案, 不依赖接收 */
volatile uint32_t g_bts_call = 0, g_bts_done = 0;

void bus_test_send(void)
{
    uint8_t b[32];
    uint16_t i;
    for(i = 0; i < sizeof(b); i++) { b[i] = (uint8_t)(0xA0 + i); }
    g_bts_call++;
    USART_DMACmd(USART1, USART_DMAReq_Rx, DISABLE);
    bus_dir_tx();
    Delay_Us(20);
    bus_send_raw(b, sizeof(b));
    bus_dir_rx();
    USART_DMACmd(USART1, USART_DMAReq_Rx, ENABLE);
    g_bts_done++;
}


/* ============ 纯轮询的压测回环服务 ============
 * 不走 DMA、不走中断, 主循环每圈扫一次 RXNE。
 * README 9.4 记录过轮询方式在 1Mbps 双向验证成功。
 */
static uint8_t  s_pl_fr[256];
static uint16_t s_pl_fi = 0;
static uint32_t s_pl_hdr = 0;
static uint8_t  s_pl_st = 0;
static uint16_t s_pl_need = 0;

void bus_echo_service(void)
{
    uint16_t guard = 0;
    uint8_t b;

    if(!s_bt_echo) { return; }

    /* 一口气把 FIFO 里能读的都读掉 */
    while((USART1->STATR & 0x20u) && guard++ < 300u)
    {
        b = (uint8_t)(USART1->DATAR & 0xFF);

        switch(s_pl_st)
        {
        case 0:
            s_pl_hdr = (s_pl_hdr >> 8) | ((uint32_t)b << 24);
            if(s_pl_hdr == BT_HDR)
            {
                s_pl_fr[0]=0xFF; s_pl_fr[1]=0xFF; s_pl_fr[2]=0xFD; s_pl_fr[3]=0x00;
                s_pl_fi = 4; s_pl_st = 1;
            }
            break;
        case 1: s_pl_fr[4] = b; s_pl_st = 2; break;
        case 2: s_pl_fr[5] = b; s_pl_st = 3; break;
        case 3:
            s_pl_fr[6] = b;
            s_pl_need = ((uint16_t)s_pl_fr[5] | ((uint16_t)b << 8)) + 7u;
            if(s_pl_need < 10u || s_pl_need > 240u) { s_pl_st = 0; break; }
            s_pl_fi = 7; s_pl_st = 4;
            break;
        case 4:
            s_pl_fr[s_pl_fi++] = b;
            if(s_pl_fi >= s_pl_need)
            {
                uint16_t crc, rxc;
                s_pl_st = 0;
                g_bt_rx++;
                g_bt_bytes += s_pl_need;
                crc = bt_crc16(&s_pl_fr[4], (uint16_t)(s_pl_need - 6u));
                rxc = (uint16_t)s_pl_fr[s_pl_need-2] | ((uint16_t)s_pl_fr[s_pl_need-1] << 8);
                if(crc != rxc) { g_bt_bad++; break; }
                if(g_bt_noecho) { break; }      /* 调试: 只收不回 */
                bus_send_raw(s_pl_fr, s_pl_need);
                bus_dir_rx();
                bus_dir_rx();
                USART1->CTLR1 |= (1u << 2);      /* 恢复 RE */
                g_bt_tx++;
            }
            break;
        }
    }
}
