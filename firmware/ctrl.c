#include <stdio.h>
#include "debug.h"
#include "ctrl.h"
#include "traj.h"
#include "sensor.h"
#include "motor.h"
#include "prof.h"

#include <math.h>

/* ---------------- 扫频 ---------------- */
#define SWEEP_AMP_MA   30.0f        /* 正弦幅值 mA */
#define SWEEP_BIAS_MA  200.0f       /* 直流偏置 mA
                                     * 必须在非零电流点测量: 参考过零时驱动方向
                                     * IN1/IN2 会翻转, 死区+摩擦使小信号模型失效.
                                     * 偏置 40mA 保证全周期都朝同一方向驱动. */
#define SWEEP_SETTLE_CYCLES  3.0f
#define SWEEP_MEAS_CYCLES   12.0f

/* 电流环扫频点: 上限 1kHz, 低频段加密以提高分辨率
 * (电流环在慢衰减下的实际带宽只有几百 Hz, 扫到 4kHz 浪费点数) */
static const uint16_t s_sw_f[SWEEP_NF] = {20, 40, 60, 80, 100, 150, 200, 300, 500, 1000};
/* 预计算 sin 表: 原实现在 ctrl_init 里用 sinf() 生成, 但 sinf 会拉入
 * __kernel_sinf / __kernel_cosf / __ieee754_rem_pio2f / __kernel_rem_pio2f /
 * two_over_pi 等约 4.8KB 代码(debug 和 release 都链接)。
 * 这里直接给出同一组值(1000*sin(2*pi*i/256), 按 C 转换规则向零截断),
 * 用 512B const 表换掉 4.8KB 数学库; 也省掉原来 512B BSS。 */
static const int16_t s_sin[256] = {
    0,24,49,73,98,122,146,170,195,219,242,266,290,313,336,359,
    382,405,427,449,471,492,514,534,555,575,595,615,634,653,671,689,
    707,724,740,757,773,788,803,817,831,844,857,870,881,893,903,914,
    923,932,941,949,956,963,970,975,980,985,989,992,995,997,998,999,
    1000,999,998,997,995,992,989,985,980,975,970,963,956,949,941,932,
    923,914,903,893,881,870,857,844,831,817,803,788,773,757,740,724,
    707,689,671,653,634,615,595,575,555,534,514,492,471,449,427,405,
    382,359,336,313,290,266,242,219,195,170,146,122,98,73,49,24,
    0,-24,-49,-73,-98,-122,-146,-170,-195,-219,-242,-266,-290,-313,-336,-359,
    -382,-405,-427,-449,-471,-492,-514,-534,-555,-575,-595,-615,-634,-653,-671,-689,
    -707,-724,-740,-757,-773,-788,-803,-817,-831,-844,-857,-870,-881,-893,-903,-914,
    -923,-932,-941,-949,-956,-963,-970,-975,-980,-985,-989,-992,-995,-997,-998,-999,
    -1000,-999,-998,-997,-995,-992,-989,-985,-980,-975,-970,-963,-956,-949,-941,-932,
    -923,-914,-903,-893,-881,-870,-857,-844,-831,-817,-803,-788,-773,-757,-740,-724,
    -707,-689,-671,-653,-634,-615,-595,-575,-555,-534,-514,-492,-471,-449,-427,-405,
    -382,-359,-336,-313,-290,-266,-242,-219,-195,-170,-146,-122,-98,-73,-49,-24,
};
static volatile uint8_t  s_sw_state = 0;   /* 0=空闲 1=稳定 2=测量 */
static uint8_t  s_sw_idx = 0;
static uint32_t s_sw_cnt = 0, s_sw_need = 0, s_sw_phase = 0, s_sw_inc = 0;
static float    s_sw_ai = 0.0f, s_sw_aq = 0.0f;
static float    s_sw_gain[SWEEP_NF], s_sw_ph[SWEEP_NF];
static volatile uint8_t s_sw_done = 0;

/* ---- 状态 ---- */
static volatile uint8_t  s_mode    = CTRL_MODE_DUTY;
static volatile uint8_t  s_enabled = 0;

static volatile int16_t  s_ref_ma  = 0;      /* 电流设定值 mA */
static volatile uint16_t s_limit   = 1000;   /* 输出限幅(占空比) */
static volatile float    s_kp      = 2.0f;   /* 占空比/mA(慢衰减堵转整定) */
static volatile float    s_ki      = 600.0f; /* 占空比/(mA·s): 10kHz 慢衰减堵转复调 */
static volatile float    s_integ   = 0.0f;   /* 积分累加器(占空比单位) */
static volatile float    s_lp      = 0.04f;  /* 一阶低通 α: 10kHz 下等效于 20kHz 的 0.02 */
static volatile float    s_fb_lp   = 0.0f;   /* 一阶低通状态 */

static volatile int16_t  s_out     = 0;      /* 最近输出 */
static volatile int16_t  s_fb_ma   = 0;      /* 最近反馈 */
/* 电流方向: +1 = IN1(正转), -1 = IN2(反转)。
 * 低边检流只测幅值, 方向由 PWM 输出决定, 这里锁存最近一次非零输出的方向。 */
static volatile int8_t   s_dir     = 1;
static volatile int16_t  s_err_ma  = 0;      /* 最近误差 */

/* ---- 母线电压前馈 ----
 * 对象增益 = V_bus/R, 正比于母线电压。
 * 用 duty = u × (V_NOM/V_bus) 归一化, 使环路增益与电池电压无关。
 * V_NOM = 8000mV (当前调参电压) */
#define V_NOM_MV   8000

static volatile float s_vm_lp = (float)V_NOM_MV;   /* 母线电压低通状态(mV) */
static volatile float s_kff   = 1.0f;              /* 前馈系数 */
static volatile uint8_t s_vbus_valid = 0u;         /* 1 = 已拿到至少一次真实 ADC 采样 */

void ctrl_set_vbus(int32_t mv)
{
    if(mv < 3000 || mv > 15000) { mv = V_NOM_MV; }      /* 失效保护 */

    /* 【重要】第一次必须直接用实测值初始化。
     * s_vm_lp 的静态初值是 V_NOM_MV(8.0V)。如果上电保护先看到这个
     * 假值，而用户把 Max Voltage Limit 设成 7.0V，就会在第一次真实
     * ADC 采样前把 8.0V 误判成过压并锁存，之后电压回到 6.4V 仍显示
     * VOLT 错误。这里首次直接置位，后续再低通。 */
    if(s_vbus_valid == 0u)
    {
        s_vm_lp = (float)mv;
        s_vbus_valid = 1u;
    }
    else
    {
        s_vm_lp += ((float)mv - s_vm_lp) * 0.10f;       /* 100Hz 采样, fc≈1.7Hz */
    }
    s_kff = (float)V_NOM_MV / s_vm_lp;
    if(s_kff < 0.5f) { s_kff = 0.5f; }
    if(s_kff > 2.0f) { s_kff = 2.0f; }
}

int32_t ctrl_vbus_mv(void) { return (int32_t)s_vm_lp; }
float   ctrl_kff(void)     { return s_kff; }

/* ---- 速度环 ---- */
static volatile float    s_vref   = 0.0f;      /* 目标转速 rpm */
static volatile float    s_vkp    = 30.0f;     /* mA/rpm (配 PLL=150Hz 时带宽 37.1Hz 且时域稳定) */
static volatile float    s_vki    = 6.0f;      /* mA/(rpm·s) 取 Kp/5 (实际运行时由控制表 76 覆盖) */
static volatile float    s_vinteg = 0.0f;
static volatile int16_t  s_vimax  = 2200;   /* 输出电流限幅 mA
                                              * 与 DXL Current Limit(38) 默认 2200mA 对齐;
                                              * 电流环实测稳定到 ±2200mA */
/* 保护阈值, 由 DXL 控制表配置(0 = 不保护):
 *   Current Limit(38)     = 2200mA (实测 6V 堵转 2231mA)
 *   Temperature Limit(31) = 70C   (与 XL330 默认一致) */
/* ---- Shutdown(63) 掩码与错误位 ----
 * Shutdown 的位定义(手册): bit0 输入电压 bit2 过温 bit4 电气 shock bit5 过载
 * 只有对应的位被打开, 该错误才会真的停机; 否则只报警。
 * 默认 53 = 0b00110101 (bit0/2/4/5 全开, 与 XL330 一致)。 */
static volatile uint8_t  s_shutdown_mask = 53u;
static volatile uint8_t  s_err_bits      = 0u;   /* Hardware Error Status 的内容 */
static volatile uint8_t  s_trip_latched  = 0u;   /* 1 = 已停机, 只能 REBOOT 恢复 */
/* 去抖计数器(10kHz 电流环节拍下计数):
 * 电压 50ms / 温度 200ms / 过载 1s —— 都必须持续满足才置位,
 * 避免电池带载瞬间跌落、NTC 单个毛刺就停机。 */
#define DB_VOLT_TICKS    500u    /* 50ms  */
#define DB_TEMP_TICKS   2000u    /* 200ms */
#define DB_LOAD_TICKS  10000u    /* 1s    */
static volatile uint16_t s_db_volt = 0u;
static volatile uint16_t s_db_temp = 0u;
static volatile uint16_t s_ovl_cnt = 0u;

#define ERR_VOLTAGE   0x01u
#define ERR_OVERHEAT  0x04u
#define ERR_SHOCK     0x10u
#define ERR_OVERLOAD  0x20u

static volatile int32_t  s_cur_limit_ma   = 2200;
static volatile int32_t  s_vmax_10 = 85;    /* Max Voltage Limit(32), 0.1V */
static volatile int32_t  s_vmin_10 = 60;    /* Min Voltage Limit(34), 0.1V */
static volatile int32_t  s_temp_limit_x10 = 700;

static volatile int16_t  s_vout   = 0;
static volatile int16_t  s_vfb    = 0;         /* 反馈 rpm x10 */

/* ---- 位置环状态(必须在 ctrl_set_mode/enable 之前声明) ---- */
static volatile float    s_pref     = 0.0f;   /* 目标角度(度) */
/* 1 = 多圈(Extended Position)模式: 误差不折到 ±180°,
 * 否则 360° 的目标会被折成 0°, 电机不动(实测多圈定位失效就是这个) */
/* 位置环反馈量纲选择: 0 = 单圈(0~360deg), 1 = 扩展多圈(连续累计角度)。
 * 定义在这里(而非 dxl.c)是因为 ch32v20x_it.c 两个版本都编译, 需要能链接到。 */
volatile uint8_t  g_dxl_ext_pos = 0u;
/* Drive Mode(10) bit0 = 方向反转。
 * 定义在这里(而非 dxl.c)是因为 ch32v20x_it.c 和 ctrl.c 两个版本都要链接到它。 */
volatile uint8_t  g_drive_dir = 0u;

static volatile uint8_t  s_multiturn = 0;
static volatile float    s_pkp      = 8.0f;   /* rpm/deg(去掉齿隙死区后实测最优: 20度151ms, 超调0.3%) */
static volatile float    s_pki      = 2.0f;   /* rpm/(deg·s) 取 Kp/5 */
static volatile float    s_pkd      = 0.5f;   /* 速度反馈阻尼。折中值: 0.25 时 20度阶跃 249ms 但满速刹车不足;
                                              * 2.0 时 20度要 318ms(巡航速度被子阻尼压低); 取 1.0 */
/* ---- 小死区 + 保持电流 ----
 * 纯闭环时静摩擦会造成 stick-slip 极限环(实测抖动 0.15~0.22 度)。
 * 死区内不做闭环修正, 改为输出一个方向指向目标的恒定小电流:
 *   - 不抖(电流恒定, 不再来回找)
 *   - 保留力矩(齿面被压紧)
 *   - 齿隙被压在一侧 */
static volatile int16_t  s_db_vgate = 3;        /* 进死区要求电机转速低于此值(rpm), 0=不限制。
                                              * 【已还原为 3】实测 3rpm 时各角度全静; 0 时偶有 0.02 抖动。
                                              * 用于防止"高速冲进死区"时预紧电流拦不住动量。 */
static volatile int16_t  s_db_igate = 10;       /* 进死区要求 |电流给定| 低于此值(mA), 0=不限制
                                              * 空载时电流小 -> 允许进死区(防背隙抖动)
                                              * 有负载时电流大 -> 不进死区(闭环全力保持) */
static volatile int16_t  s_db_ighyst = 5;      /* 电流门限的迟滞(mA), 防止电流在阈值附近抖动 */


static volatile int16_t  s_pdb      = 70;    /* 死区半宽, 单位 0.01 度 (50 = 0.50 度)。
                                              * 放大到 0.5 度以兼容个体差异(不同电机的静摩擦/齿隙不同) */
static volatile int16_t  s_hold_ma  = 3;     /* 死区内保持电流 mA。加在电流给定上(电流环输入端),
                                              * 速度环积分器在死区冻结所以不会被抵消。正负都试, 推荐 3~5mA */
static volatile uint8_t  s_db_enable = 1u;   /* 1 = 启用死区/预紧逻辑，0 = 关闭并走正常闭环 */
static volatile uint8_t  s_pos_hold = 0u;    /* 1 = 当前在死区内 */
static volatile int16_t  s_hold_out = 0;
static volatile uint8_t  s_hold_dir = 3u;   /* 偏置方向: 0=跟随误差 1=固定正 2=固定负 3=与误差反向(默认, 2026-11-19 基线)
                                              * 实测"与误差反向"配合电流门限时各角度抖动全为 0 */     /* 死区内的保持电流(带符号) */

static volatile float    s_pkv      = 0.0f;   /* 速度前馈增益 */
static volatile float    s_pka      = 0.0f;   /* 加速度前馈增益 */
static volatile float    s_pilim_frac = 0.5f;  /* 位置环积分限幅占 PVMAX 的比例 */
static volatile float    s_vilim_frac = 0.5f;  /* 速度环积分限幅占 VIMAX 的比例 */
static volatile float    s_ilim_frac  = 1.0f;  /* 电流环积分限幅占输出限幅的比例(允许积分覆盖全输出) */
static volatile int16_t  s_pvmax    = 55;         /* 输出速度限幅 rpm(6V 时电机最高约 55rpm) */
static volatile float    s_pinteg   = 0.0f;
static float    s_plast_err = 0.0f;
static float    s_pref_last = 0.0f;
static float    s_pref_d  = 0.0f;   /* 参考速度(度/秒) */
static float    s_pref_dd = 0.0f;   /* 参考加速度(度/秒²) */
static uint32_t s_traj_t_us = 0;   /* 轨迹上次推进的 TIM4 时刻(us) */
static float    s_dprev   = 0.0f;   /* 上一拍参考速度, 用于求加速度 */
static volatile int16_t  s_pout   = 0;
static volatile float    g_pos_err = 0.0f;   /* 位置环最近一次的误差(供速度环做过渡带限流) */
static volatile float    s_pfb    = 0.0f;

void  ctrl_vel_set_ref(float rpm)   { s_vref = rpm; }
float ctrl_vel_ref(void)            { return s_vref; }
void  ctrl_vel_set_gains(float kp, float ki) { s_vkp = kp; s_vki = ki; }
float ctrl_vel_kp(void)             { return s_vkp; }
float ctrl_vel_ki(void)             { return s_vki; }
void  ctrl_vel_set_imax(uint16_t ma){ s_vimax = (int16_t)ma; }
void  ctrl_set_cur_limit(uint16_t ma){ s_cur_limit_ma  = (int32_t)ma; }
uint16_t ctrl_cur_limit(void)        { return (uint16_t)s_cur_limit_ma; }
uint16_t ctrl_temp_limit(void)       { return (uint16_t)s_temp_limit_x10; }
uint16_t ctrl_vel_imax(void)        { return (uint16_t)s_vimax; }
int16_t ctrl_vel_out(void)          { return s_vout; }
int16_t ctrl_pos_holdflag(void)     { return (int16_t)s_pos_hold; }
int16_t ctrl_vel_integ(void)        { return (int16_t)s_vinteg; }
int16_t ctrl_vel_fb(void)           { return s_vfb; }

/* ---- 过载保护 ---- */
/* 过流/过温阈值现在由 DXL 控制表来配置 —— 默认值保持原来的手感:
 *   Current Limit(38)     = 2200mA (实测 6V 堵转 2231mA)
 *   Temperature Limit(31) = 70C   (与 XL330 默认值一致, 原来硬编码 60C 偏保守)
 * 归零表示"不触发保护"。 */
#define OVL_TIME_SAMPLES 10000     /* 10kHz 下 1 秒 */


static volatile uint8_t  s_fault   = 0;
volatile int16_t         g_temp_x10 = 0;   /* 主循环更新的最近温度 */

/* 调试计数器(用 openocd 读取) */
volatile uint32_t g_dbg_isr    = 0;   /* ctrl_step 被调用次数 */
volatile uint32_t g_dbg_active = 0;   /* 实际执行闭环的次数 */

/* ADC 原始值 → 电流(mA)
 * 25mΩ 分流 + INA181A1(增益20) → 0.5 V/A (V0.2 改版)
 * REF = 1.65V, ADC 12 位 / 3.3V
 * 取反: 正向驱动时 ADC 值低于中点 */
static inline int16_t adc_to_ma(uint16_t adc)
{
    /* 整数版: (adc*3300/4095) - 1650
     * 原来用 float, RV32 无 FPU, 一次软件浮点除法约 200~300 周期,
     * 在电流环 ISR 里占约 40% CPU。整数除法只要 ~30 周期。 */
    /* 分流电阻压降(mV): adc*3300/4095 - 1650
     * V0.2 的 R2 = 25mΩ + INA181 增益20 = 0.5 V/A = 500 mV/A
     *   -> 1 mV 压降 = 2 mA 电流, 所以要把 mV 再乘 2 才是 mA。
     * (旧板 50mΩ 时是 1 V/A, mV 和 mA 数值相等, 改板后这里必须乘 2,
     *  否则环路反馈只有真实值的一半, 等效增益全部偏小。) */
    return (int16_t)(((((int32_t)adc * 3300) + 2047) / 4095 - 1650) * 2);
}

void ctrl_init(void)
{
    traj_init();

    /* 重新启动时先让电压保护等待第一次真实采样；main() 会在
     * motor_init() 之前用实测母线电压调用 ctrl_set_vbus() 完成初始化。 */
    s_vm_lp     = (float)V_NOM_MV;
    s_kff       = 1.0f;
    s_vbus_valid = 0u;

    s_mode    = CTRL_MODE_DUTY;
    s_enabled = 0;
    s_ref_ma  = 0;
    s_limit   = 1000;
    /* 速度环整定结论(实测): 现有 Kp=100/Ki=150/PLL=80Hz 就是最优,
     *   稳态: 5/10/20 rpm -> 4.98±0.43 / 10.01±0.75 / 20.06±1.10
     *   再高就会: Kp=200/Ki=300/PLL=150 -> 10rpm 时 std 1.48, 20rpm 只到 19.58
     *             Kp=300/Ki=500/PLL=200 -> 跟踪直接失效(10rpm 只到 3.87)
     *             PLL 提到 150Hz -> 低速抖动飙到 4.11
     *   带宽约 27 Hz, 受机械惯性和 PLL 带宽限制, 不是靠加增益能突破的。
     *
     * 电流环整定结果(堵转实测, 快衰减 coast, 控制区间映射 50~100%, 6V 母线):
     *   Kp=1.5, Ki=200, α=0.2   -> 带宽约 1373 Hz
     *   稳态误差: 参考 50/200/500/1000/1500/2000mA
     *            -> 实测 50.3/200.3/500.2/999.9/1499.8/1999.9 (误差 <0.3mA)
     *   纹波 std: 0.9~4.4 mA
     *   稳定范围: 双向 ±2000 mA(堵转电流 2.4A), 2200mA 起占空比接近饱和
     *
     *   为什么不调更高:
     *     低边 ISEN 检流 + 快衰减 => 平均电压 = V*(2D-1), duty=500 是死区,
     *     死区上方对象增益很陡(~3mA/duty), 增益一高就极限环。
     *     实测 Kp=2/Ki=300 只能稳到 600mA; Kp=3/Ki=32000 几毫安就振。
     *   扫频偏置必须设在有代表性的工作点(现用 200mA): 开环曲线是凸的,
     *   40mA 处对象增益只有 200mA 处的 1/5, 在那里扫出来的带宽会严重偏低。
     *   要真正做高带宽电流环, 需把检流电阻挪到电机回路串联(见 README)。
     *
     * 【2026-12-18 慢衰减 + 10kHz 堵转复调】
     *   Kp=2, Ki=600, α=0.04, CILIM=1.0;
     *   目标 50/100/200/300mA 阶跃, 滤波电流 10-90% 上升约
     *   11.6/8.6/7.1/5.4ms, 稳态误差 <1mA;
     *   Kp=3/4 与 Ki=800 的原始电流尖峰更大, 未采用。 */
    s_kp      = 2.0f;
    s_ki      = 600.0f;
    s_lp      = 0.04f;
    s_integ   = 0.0f;
    s_out     = 0;
    s_fb_ma   = 0;
    s_err_ma  = 0;
}

/* ---------------- 参数设置 ---------------- */
/* ================== PWM Slope(62) ==================
 * 手册: "The PWM duty will be linearly interpolated with a set slope by
 *  PWM Slope(62) and be forwarded to the motor's inverter."
 * 单位 1.977 mV/ms, 默认 140 (=276.84 mV/ms), 范围 0~255。
 * 手册例: Goal PWM 0->885、5V 供电时, 到达时间 = 5000/276.84 ≈ 18ms。
 *
 * 实现: 限制"每拍允许的占空比变化量"。
 *   每拍时间 = 100us = 0.10ms (10kHz)
 *   每拍允许电压变化 = slope_raw * 1.977 * 0.10  [mV]
 *   换算成 permil(0~1000)  = 上式 * 1000 / Vbus
 * 归零立即生效(安全方向不能延迟), 并把斜坡状态清零保持同步。
 * slope_raw = 0 视为不限制。 */
static volatile int32_t s_pwm_slope_raw = 0;   /* PWM Slope(62): 默认 0 = 不做斜坡 */
/* 【默认改为 0, 与 XL330 的 140 不同】
 * 140 对应满量程(1000permil)要 476 个控制周期 ≈ 23.8ms, 而位置环
 * 周期只有 2ms。一阶斜坡在环路里就是相位滞后, 滞后量远超环路带宽,
 * 会让位置环失稳 —— 实测: 默认 140 时到位后持续抖动, 设为 0 立刻消失。
 * 手册的 140 是针对真机内部控制器设计的, 我们的环路增益/带宽不同,
 * 直接照搬会破坏稳定性, 所以默认关闭。
 * 需要时可由上位机写 PWM Slope(62) 打开(0~255, 越大越陡)。 */
static volatile float   s_out_sloped    = 0.0f;

static void motor_out(int16_t v)
{
    int32_t vbus = ctrl_vbus_mv();
    if(vbus < 1000) { vbus = 8000; }

    if(s_pwm_slope_raw <= 0 || v == 0)
    {
        s_out_sloped = (float)v;            /* 不限制 / 归零立即生效 */
    }
    else
    {
        float max_dp = ((float)s_pwm_slope_raw * 1.977f * 0.10f)
                     * 1000.0f / (float)vbus;
        float d = (float)v - s_out_sloped;
        if(d >  max_dp) { d =  max_dp; }
        if(d < -max_dp) { d = -max_dp; }
        s_out_sloped += d;
    }
    motor_set((int16_t)s_out_sloped);
}

void ctrl_set_mode(uint8_t m)
{
    if(m == s_mode) { return; }

    /* 切换模式时先把输出归零, 避免跳变 */
    s_enabled = 0;
    s_integ   = 0.0f;
    s_vinteg  = 0.0f;
    s_pinteg  = 0.0f;
    s_plast_err = 0.0f;
    s_pref_d  = 0.0f;
    s_pref_dd = 0.0f;
    s_dprev   = 0.0f;
    s_pref_last = s_pref;
    s_out     = 0;
    s_pout    = 0;
    s_vout    = 0;
      s_pos_hold  = 0u;   /* 切模式清死区标志, 否则会钉住其他环的输出 */
      s_hold_out  = 0;
    motor_coast();        /* 切模式会清 s_enabled -> 力矩已关, 用滑行 */
    s_mode = m;
}

uint8_t ctrl_mode(void)    { return s_mode; }

void ctrl_set_enable(uint8_t en)
{
    /* Shutdown 之后只能靠 REBOOT 恢复(手册明确要求) ——
     * 此时主机写 Torque Enable=1 一律拒绝, 否则"停机保护"形同虚设。 */
    if(en && s_trip_latched) { en = 0u; }

    if(!en)
    {
        /* 先清使能, 防止 TIM3 ISR 在本函数执行中把旧输出写回电机 */
        s_enabled = 0u;
        s_integ  = 0.0f;
        s_vinteg = 0.0f;
        s_pinteg = 0.0f;
        s_pref_last = s_pref;
        s_out   = 0;
        motor_coast();     /* 扭矩关闭 -> 滑行(高阻), 不是刹车 */
        return;
    }

    if(!s_enabled)
    {
        s_fault = 0; s_ovl_cnt = 0;
        s_integ  = 0.0f;                         /* 电流环积分 */
        s_pinteg = 0.0f;                         /* 位置环积分 */
        s_vinteg = 0.0f;                         /* 速度环积分 */
        s_pref_last = s_pref;                    /* 对齐微分基准, 避免使能瞬间产生尖峰 */
        s_fb_lp = (float)adc_to_ma(sens_cur_adc_avg());   /* 低通状态对齐当前值 */
    }
    s_enabled = 1u;
}

uint8_t ctrl_enabled(void) { return s_enabled; }

/* DUTY 模式开环占空比输出(-1000 ~ +1000)。
 * 只有内部模式确实是 DUTY、且已使能、无故障时才真正驱动电机;
 * 其它情况一律输出 0, 避免在闭环模式下被外部直接接管输出。 */
/* 【PWM 模式改为状态驱动】
 * 原来这里是"一次性推送": 扭矩没开时直接 return, 目标值被丢弃;
 * 于是"先写 Goal PWM 再使能"这种正常流程会导致完全没有输出
 * (Goal PWM 读回 300, 但 Present PWM = 0, 电机不动)。
 * 现在只记录目标, 由 10kHz 的 ctrl_step 每拍施加 —— 与位置/速度/电流
 * 模式的做法一致, 扭矩关时写目标会被记住, 使能后立刻生效。 */
static volatile int16_t s_goal_duty = 0;

void ctrl_set_duty(int16_t duty_pm)
{
    if(duty_pm >  1000) { duty_pm =  1000; }
    if(duty_pm < -1000) { duty_pm = -1000; }
    s_goal_duty = duty_pm;
}

int16_t ctrl_duty(void) { return s_goal_duty; }

void ctrl_set_ref_ma(int16_t ma)   { s_ref_ma = ma; }
int16_t ctrl_ref_ma(void)          { return s_ref_ma; }

void ctrl_set_limit(uint16_t duty)
{
    if(duty > 1000u) { duty = 1000u; }
    s_limit = duty;
}

uint16_t ctrl_limit(void) { return s_limit; }

void ctrl_set_gains(float kp, float ki)
{
    s_kp = kp;
    s_ki = ki;
}

void ctrl_set_lpf(float alpha)
{
    if(alpha < 0.01f) { alpha = 0.01f; }
    if(alpha > 1.0f)  { alpha = 1.0f; }
    s_lp = alpha;
}

float ctrl_lpf(void) { return s_lp; }

float ctrl_kp(void) { return s_kp; }
float ctrl_ki(void) { return s_ki; }

int16_t ctrl_out(void)    { return s_out; }
int16_t ctrl_fb_ma(void)  { return s_fb_ma; }
int8_t  ctrl_dir(void)   { return s_dir; }
int16_t ctrl_err_ma(void) { return s_err_ma; }

uint8_t ctrl_fault(void) { return s_fault; }

/* 保护动作: 立即关 PWM, 退出闭环 */
static void fault_trip(void)
{
    s_fault         = 1;
    s_enabled       = 0;
    s_trip_latched  = 1u;       /* 锁存: 之后 ctrl_set_enable(1) 会被拒绝 */
    s_integ         = 0.0f;
    s_out           = 0;
    motor_coast();              /* 故障停机 = 掉扭矩 -> 滑行 */
}

/* 在 10 kHz 电流环中断里调用: 过流/过温保护 */
static void protect_step(int16_t fb)
{
    int16_t t;

    if(s_fault) { return; }

    /* 每拍重新计算当前错误位, 再按 Shutdown(63) 掩码决定是否停机。
     * 这就是 Shutdown 的作用: 掩码里没打开的位只报警, 不停机。 */
    {
        uint8_t e = 0u;

        /* ---- bit0 输入电压: 过压/欠压, 持续 50ms 才算 ---- */
        if(s_vbus_valid != 0u)
        {
            uint8_t bad = 0u;
            int32_t v10 = ctrl_vbus_mv() / 100;
            if(s_vmax_10 > 0 && v10 > s_vmax_10) { bad = 1u; }
            if(s_vmin_10 > 0 && v10 < s_vmin_10) { bad = 1u; }
            if(bad) { if(s_db_volt < DB_VOLT_TICKS) { s_db_volt++; } }
            else    { s_db_volt = 0u; }
            if(s_db_volt >= DB_VOLT_TICKS) { e |= ERR_VOLTAGE; }
        }
        else
        {
            /* 还没有有效采样，不参与过压/欠压判断。 */
            s_db_volt = 0u;
        }

        /* ---- bit2 过温: 持续 200ms 才算 ---- */
        t = g_temp_x10;
        if(s_temp_limit_x10 > 0 && t > (int16_t)s_temp_limit_x10)
        {
            if(s_db_temp < DB_TEMP_TICKS) { s_db_temp++; }
        }
        else { s_db_temp = 0u; }
        if(s_db_temp >= DB_TEMP_TICKS) { e |= ERR_OVERHEAT; }

            /* ---- bit5 过载: 手册定义为 "persistent load that exceeds
             *      maximum output"。"maximum output" 随模式不同而不同:
             *        PWM 模式(16): 输出就是【占空比】 -> 判占空比饱和
             *        其它模式    : 输出是【电流/扭矩】 -> 判电流达到限值
             * 两种都要求【电机基本不转】(被堵住), 否则高速运行也会被判过载。
             *
             * 只用占空比判据在模式 5 下会漏检:
             *   Goal Current=2200mA、堵转时电流 = V/R,
             *   占空比 ≈ 2200mA*2.5Ω / 8.2V ≈ 67%, 永远到不了 98%。
             * 只用电流判据在 PWM 模式下不适用(没有电流限值的语义)。 */
            int32_t out_abs = (s_out < 0) ? -(int32_t)s_out : (int32_t)s_out;
            float   vabs    = fabsf((float)g_vel_pll * 0.1f);
            uint8_t ovl_hit = 0u;

            if(s_mode == CTRL_MODE_DUTY)
            {
                /* PWM 模式: 占空比饱和(硬件满量程 1000permil) */
                if(out_abs * 100 >= 1000 * 98) { ovl_hit = 1u; }
            }
            else
            {
                /* 其它模式: 电流给定达到有效电流限值的 95% */
                int32_t ilim = (int32_t)s_vimax;   /* 模式5=Goal Current, 其它=Current Limit */
                float   ima  = fabsf((float)s_ref_ma);
                if(ilim > 0 && ima * 100.0f >= (float)ilim * 95.0f) { ovl_hit = 1u; }
                /* 同时保留占空比饱和判据(两种模式都覆盖) */
                if(out_abs * 100 >= 1000 * 98) { ovl_hit = 1u; }
            }

            /* 扭矩未使能时没有输出，Goal Current 的寄存器值不应累计过载。
             * 否则主机在 Torque=0 时先写电流模式目标，还没使能扭矩，
             * 过 1 秒就会提前锁存 OL，随后使能被拒绝。 */
            if(s_enabled != 0u && ovl_hit != 0u && vabs < 5.0f)
            {
                if(s_ovl_cnt < DB_LOAD_TICKS) { s_ovl_cnt++; }
            }
            else { s_ovl_cnt = 0u; }
            if(s_ovl_cnt >= DB_LOAD_TICKS) { e |= ERR_OVERLOAD; }
        

        s_err_bits = e;

        /* 错误位 & Shutdown 掩码 非空 -> 停机 */
        if((e & s_shutdown_mask) != 0u) { fault_trip(); return; }
    }
}

/* ---------------- 扫频 ---------------- */
void ctrl_sweep_start(void)
{
    s_sw_idx = 0; s_sw_done = 0;
    s_sw_state = 1;
    s_sw_cnt = 0; s_sw_ai = 0.0f; s_sw_aq = 0.0f;
    s_sw_phase = 0;
    s_sw_inc = (uint32_t)(((double)s_sw_f[0] / 10000.0) * 4294967296.0);
    s_sw_need = (uint32_t)(SWEEP_SETTLE_CYCLES * 10000.0f / (float)s_sw_f[0]);
}

uint8_t ctrl_sweep_done(void) { return s_sw_done; }
uint16_t ctrl_sweep_f(uint8_t i) { return (i < SWEEP_NF) ? s_sw_f[i] : 0; }
float   ctrl_sweep_gain(uint8_t i) { return (i < SWEEP_NF) ? s_sw_gain[i] : 0.0f; }
float   ctrl_sweep_phase(uint8_t i){ return (i < SWEEP_NF) ? s_sw_ph[i] : 0.0f; }

/* 在 ISR 里推进扫频状态机, 返回正弦参考(mA) */
static float sweep_tick(void)
{
    uint32_t ix = (s_sw_phase >> 24) & 0xFFu;
    float    sv = (float)s_sin[ix] / 1000.0f;
    float    cv = (float)s_sin[(ix + 64u) & 0xFFu] / 1000.0f;

    if(s_sw_state == 2u)
    {
        s_sw_ai += s_fb_lp * sv;
        s_sw_aq += s_fb_lp * cv;
    }
    s_sw_phase += s_sw_inc;
    s_sw_cnt++;
    return SWEEP_AMP_MA * sv;
}

/* 扫频状态推进(在主循环里轮询调用, 不占 ISR) */
void ctrl_sweep_poll(void)
{
    if(s_sw_state == 0u) { return; }

    if(s_sw_cnt < s_sw_need) { return; }

    if(s_sw_state == 1u)               /* 稳定结束 -> 开始测量 */
    {
        s_sw_state = 2u;
        s_sw_cnt = 0; s_sw_ai = 0.0f; s_sw_aq = 0.0f;
        s_sw_need = (uint32_t)(SWEEP_MEAS_CYCLES * 10000.0f / (float)s_sw_f[s_sw_idx]);
        return;
    }

    /* 测量结束 -> 结算 */
    {
        float n = (float)s_sw_cnt;
        float amp = 2.0f * sqrtf(s_sw_ai * s_sw_ai + s_sw_aq * s_sw_aq) / n;
        s_sw_gain[s_sw_idx] = amp / SWEEP_AMP_MA;
        s_sw_ph[s_sw_idx]   = atan2f(s_sw_aq, s_sw_ai) * 57.29578f;

        s_sw_idx++;
        if(s_sw_idx >= SWEEP_NF)
        {
            s_sw_state = 0u; s_sw_done = 1u;
            return;
        }
        s_sw_state = 1u; s_sw_cnt = 0; s_sw_phase = 0;
        s_sw_inc  = (uint32_t)(((double)s_sw_f[s_sw_idx] / 10000.0) * 4294967296.0);
        s_sw_need = (uint32_t)(SWEEP_SETTLE_CYCLES * 10000.0f / (float)s_sw_f[s_sw_idx]);
    }
}

/* ---------------- 速度环扫频 ----------------
 * 把正弦注入转速目标, 用锁相法测速度响应。
 * 频段 1~20Hz(机械系统的有效范围), 幅值 ±15rpm。
 */
#define VSW_NF      8
#define VSW_AMP     4.0f    /* 正弦幅值 rpm
                             * 必须远小于电机最高转速(实测约 20rpm), 否则参考
                             * 大半时间不可达 -> 输出长期饱和 -> 扫出来"增益很低" */
#define VSW_SETTLE  3.0f
#define VSW_MEAS    8.0f

static const uint8_t s_vsw_f[VSW_NF] = {1, 2, 5, 10, 20, 40, 70, 100};
static volatile float    s_vsw_bias = 10.0f;   /* 偏置转速: 避开齿隙, 同时留在可达范围内 */
static volatile uint8_t  s_vsw_state = 0;
static uint8_t  s_vsw_idx = 0;
static uint32_t s_vsw_cnt = 0, s_vsw_need = 0, s_vsw_ph = 0, s_vsw_inc = 0;
static float    s_vsw_ai = 0, s_vsw_aq = 0;
static float    s_vsw_gain[VSW_NF], s_vsw_phz[VSW_NF];
static volatile uint8_t s_vsw_done = 0;

void ctrl_vsweep_start(void)
{
    s_vsw_idx = 0; s_vsw_done = 0; s_vsw_state = 1;
    s_vsw_cnt = 0; s_vsw_ai = 0; s_vsw_aq = 0; s_vsw_ph = 0;
    s_vsw_inc  = (uint32_t)(((double)s_vsw_f[0] / 1000.0) * 4294967296.0);
    s_vsw_need = (uint32_t)(VSW_SETTLE * 1000.0f / (float)s_vsw_f[0]);
}
uint8_t ctrl_vsweep_done(void) { return s_vsw_done; }
uint16_t ctrl_vsw_f(uint8_t i) { return (i < VSW_NF) ? s_vsw_f[i] : 0; }
float   ctrl_vsw_gain(uint8_t i) { return (i < VSW_NF) ? s_vsw_gain[i] : 0.0f; }
float   ctrl_vsw_phase(uint8_t i){ return (i < VSW_NF) ? s_vsw_phz[i] : 0.0f; }

/* 在 2 kHz 速度环里调用: 扫频时覆盖 vref */
static void vsweep_tick(void)
{
    uint32_t ix = (s_vsw_ph >> 24) & 0xFFu;
    float    sv = (float)s_sin[ix] / 1000.0f;
    float    cv = (float)s_sin[(ix + 64u) & 0xFFu] / 1000.0f;

    if(s_vsw_state == 2u)
    {
        s_vsw_ai += (float)s_vfb * 0.1f * sv;
        s_vsw_aq += (float)s_vfb * 0.1f * cv;
    }
    s_vsw_ph += s_vsw_inc;
    s_vsw_cnt++;
    s_vref = s_vsw_bias + VSW_AMP * sv;   /* 偏置 + 正弦 */
}

void ctrl_vsweep_set_bias(float rpm) { s_vsw_bias = rpm; }
float ctrl_vsweep_bias(void) { return s_vsw_bias; }

void ctrl_vsweep_poll(void)
{
    if(s_vsw_state == 0u) { return; }
    if(s_vsw_cnt < s_vsw_need) { return; }

    if(s_vsw_state == 1u)
    {
        s_vsw_state = 2u; s_vsw_cnt = 0; s_vsw_ai = 0; s_vsw_aq = 0;
        s_vsw_need = (uint32_t)(VSW_MEAS * 2000.0f / (float)s_vsw_f[s_vsw_idx]);
        return;
    }
    {
        float n = (float)s_vsw_cnt;
        float amp = 2.0f * sqrtf(s_vsw_ai*s_vsw_ai + s_vsw_aq*s_vsw_aq) / n;
        s_vsw_gain[s_vsw_idx] = amp / VSW_AMP;
        s_vsw_phz[s_vsw_idx]  = atan2f(s_vsw_aq, s_vsw_ai) * 57.29578f;

        s_vsw_idx++;
        if(s_vsw_idx >= VSW_NF) { s_vsw_state = 0u; s_vsw_done = 1u; s_vref = 0; return; }
        s_vsw_state = 1u; s_vsw_cnt = 0; s_vsw_ph = 0;
        s_vsw_inc  = (uint32_t)(((double)s_vsw_f[s_vsw_idx] / 2000.0) * 4294967296.0);
        s_vsw_need = (uint32_t)(VSW_SETTLE * 2000.0f / (float)s_vsw_f[s_vsw_idx]);
    }
}

/* ---------------- 位置环扫频 ----------------
 * 正弦注入位置目标, 锁相测位置响应。
 * 频段 0.5~8Hz(位置环带宽 ~4Hz), 幅值 ±20度。
 */
#define PSW_NF      8
#define PSW_AMP     20.0f
#define PSW_SETTLE  2.0f
#define PSW_MEAS    6.0f

/* 频率 x10: 0.5 1.0 1.5 2.0 3.0 4.0 6.0 8.0 Hz */
static const uint8_t s_psw_f[PSW_NF] = {5, 10, 15, 20, 30, 40, 60, 80};
static volatile uint8_t s_psw_state = 0;
static uint8_t  s_psw_idx = 0;
static uint32_t s_psw_cnt = 0, s_psw_need = 0, s_psw_ph = 0, s_psw_inc = 0;
static float    s_psw_ai = 0, s_psw_aq = 0, s_psw_base = 0;
static float    s_psw_gain[PSW_NF], s_psw_phz[PSW_NF];
static volatile uint8_t s_psw_done = 0;

void ctrl_psweep_start(void)
{
    s_psw_base = s_pref;
    s_psw_idx = 0; s_psw_done = 0; s_psw_state = 1;
    s_psw_cnt = 0; s_psw_ai = 0; s_psw_aq = 0; s_psw_ph = 0;
    s_psw_inc  = (uint32_t)((((float)s_psw_f[0] * 0.1f) / 1000.0f) * 4294967296.0);
    s_psw_need = (uint32_t)(PSW_SETTLE * 500.0f / ((float)s_psw_f[0] * 0.1f));   /* tick 在 500Hz 位置环 */
}
uint8_t  ctrl_psweep_done(void)   { return s_psw_done; }
uint16_t ctrl_psw_f10(uint8_t i)  { return (i < PSW_NF) ? s_psw_f[i] : 0; }
float    ctrl_psw_gain(uint8_t i) { return (i < PSW_NF) ? s_psw_gain[i] : 0.0f; }
float    ctrl_psw_phase(uint8_t i){ return (i < PSW_NF) ? s_psw_phz[i] : 0.0f; }

static void psweep_tick(void)
{
    uint32_t ix = (s_psw_ph >> 24) & 0xFFu;
    float    sv = (float)s_sin[ix] / 1000.0f;
    float    cv = (float)s_sin[(ix + 64u) & 0xFFu] / 1000.0f;

    if(s_psw_state == 2u)
    {
        /* 相对基准角度取差值并解环绕, 否则基准在 0/360 附近时
         * ±20° 正弦会被截成锯齿, 锁相结果完全失真 */
        float m = s_pfb - s_psw_base;
        while(m >  180.0f) { m -= 360.0f; }
        while(m < -180.0f) { m += 360.0f; }
        s_psw_ai += m * sv;
        s_psw_aq += m * cv;
    }
    s_psw_ph += s_psw_inc;
    s_psw_cnt++;
    s_pref = s_psw_base + PSW_AMP * sv;
}

void ctrl_psweep_poll(void)
{
    if(s_psw_state == 0u) { return; }
    if(s_psw_cnt < s_psw_need) { return; }

    if(s_psw_state == 1u)
    {
        s_psw_state = 2u; s_psw_cnt = 0; s_psw_ai = 0; s_psw_aq = 0;
        s_psw_need = (uint32_t)(PSW_MEAS * 500.0f / ((float)s_psw_f[s_psw_idx] * 0.1f));
        return;
    }
    {
        float n = (float)s_psw_cnt;
        float amp = 2.0f * sqrtf(s_psw_ai*s_psw_ai + s_psw_aq*s_psw_aq) / n;
        s_psw_gain[s_psw_idx] = amp / PSW_AMP;
        s_psw_phz[s_psw_idx]  = atan2f(s_psw_aq, s_psw_ai) * 57.29578f;

        s_psw_idx++;
        if(s_psw_idx >= PSW_NF) { s_psw_state = 0u; s_psw_done = 1u; s_pref = s_psw_base; return; }
        s_psw_state = 1u; s_psw_cnt = 0; s_psw_ph = 0;
        s_psw_inc  = (uint32_t)((((float)s_psw_f[s_psw_idx] * 0.1f) / 1000.0f) * 4294967296.0);
        s_psw_need = (uint32_t)(PSW_SETTLE * 1000.0f / ((float)s_psw_f[s_psw_idx] * 0.1f));
    }
}

/* ---------------- 1 kHz 位置环 ----------------
 * 【调参结论】位置环带宽 ~3.8Hz, 已到串级结构的上限:
 *   Kp=8  Ki=20 Kd=0.05  -> 3.75 Hz (超调 0.59%)
 *   Kp=12 Ki=30 Kd=0.1   -> 3.75 Hz (超调 2.22%)
 *   Kp=16 Ki=40 Kd=0.1   -> 3.72 Hz (超调 5.68%)
 * 增益再大带宽不涨, 因为位置环带宽 ≈ 速度环带宽/5 = 19.7/5 = 3.9Hz,
 * 这是串级控制的标准比例。提高位置环带宽必须先提高速度环带宽,
 * 而速度环已受机械谐振限制(见速度环注释)。
 * 提高 PVMAX 到 200 也只到 3.82Hz, 说明不是速度限幅造成的。
 *
 * 串级: 位置环输出速度给定, 交给速度环执行。
 * PID + 速度前馈 + 加速度前馈。
 */
#define CTRL_POS_DT   2.0e-3f
/* 位置死区(度): 齿轮间隙约 1~1.5 度, 误差小于死区时不再驱动。
 * 否则环路会在间隙内反复冲过再反打 -> 目标点附近持续振荡(实测峰峰 0.9~4.8 度),
 * 电流和占空比跟着大幅摆动。死区内的精度由机械间隙决定, 软件无法更好。 */



void  ctrl_pos_set_ref(float deg)
{
    /* 直接设定位置参考时, 旧 Profile 轨迹不能继续覆盖新目标。
     * 否则 Torque=0 时先启动过轨迹、再以 Profile=0 写 Goal 时,
     * 下一控制拍仍会按旧 s_gl 运行。 */
    traj_cancel();

    /* 大幅换目标时清掉积分历史: 上一个大行程积累的积分对新目标没有意义。
     * 但拖动滑动条时参考在连续变化, 此时绝不能清 —— 快速拖动时每个 20ms
     * 的增量就超过 5 度, 积分器会被反复清零, 环路退化成纯 PD,
     * 稳态误差消不掉, 表现为"拖滑动条跟随滞后/顿挫"。
     * 所以只在参考已经静止(|s_pref_d| 很小)时才清。 */
    /* 只清位置环积分 —— 速度环积分【故意不清】。
     * (曾以"新目标要清速度环积分"的假设加过一行 s_vinteg=0, 但那个
     *  诊断是错的: 动作变慢的真因是轨迹速度默认 20rpm。清速度环积分
     *  会在每次换目标时引入速度环瞬态, 恢复原设计。) */
    if(fabsf(deg - s_pref) > 5.0f && fabsf(s_pref_d) < 0.5f) { s_pinteg = 0.0f; }
    s_pref = deg;
}
float ctrl_pos_ref(void)           { return s_pref; }
void  ctrl_pos_set_multiturn(uint8_t on) { s_multiturn = on ? 1u : 0u; }
/* 连续位置重基准后, 把位置环目标也偏移同样的角度, 保持目标不变。
 * 重基准发生时已有 Profile 轨迹正在运行的话, 轨迹规划器内部的
 * s_pos/s_gl 也必须一起平移, 否则目标仍停在旧的多圈坐标里。
 * s_pref_last 同步平移, 避免下一拍的数值微分出现人为尖峰。 */
void  ctrl_pos_shift_ref(float d_deg)
{
    __disable_irq();
    s_pref      += d_deg;
    s_pref_last += d_deg;
    traj_shift(d_deg);
    __enable_irq();
}

/* ---- 轨迹规划接口(对应 XL330 的 Goal Position / Profile Vel / Profile Acc) ---- */
void  ctrl_pos_goto(float deg)
{
    /* 对应 XL330 的 Goal Position(116):
     *   Profile Velocity     = 0  -> 不使用 Profile(Step Instruction) -> 直接跳变
     *   Profile Velocity    != 0  -> 按速度曲线规划
     *   Profile Acceleration = 0  -> 无限加速度 -> 矩形轮廓(瞬间到峰值速度)
     *
     * 运动中换目标时:
     *   - 新轨迹以"当前参考速度"作为初速度, 速度连续, 不会出现
     *     "参考突然停住 -> 环路猛刹 -> 再从零加速"的顿挫
     *   - 同时清掉位置积分: 上一个行程积累的积分对新目标没有意义。
     *     换目标后环路短暂退化成 PD, 由 P 项和速度前馈重新建立跟踪,
     *     这是有意为之(用户选择)。 */
    /* 轨迹开关看 Profile Velocity(=0 表示不使用 Profile, 直接跳变);
     * Profile Acceleration = 0 只表示矩形轮廓, 不关闭轨迹。 */
    if(traj_vel() <= 0.0f)
    {
        ctrl_pos_set_ref(deg);
        s_pinteg = 0.0f;
        return;
    }
    traj_start_v(s_pref, traj_moving() ? traj_ref_vel() : 0.0f, deg);
    s_pinteg = 0.0f;
}
void  ctrl_pos_prof(float v, float a)
{
      /* Profile Velocity 是"期望的最高速度", 还要再受 Velocity Limit(44)
       * 的限制 —— 真机也是这样。不钳的话, 用户把 Profile Velocity 设得比
       * 电机能力高时, 轨迹规划器会按做不到的速度规划, 实际永远追不上,
       * 表现成"目标到不了"(实测 PV=480(110rpm) 超过 55rpm 上限就是这样)。 */
    if(s_pvmax > 0 && v > (float)s_pvmax) { v = (float)s_pvmax; }
    traj_set_profile(v, a);
}
float ctrl_pos_prof_vel(void)      { return traj_vel(); }
float ctrl_pos_prof_acc(void)      { return traj_acc(); }
uint8_t ctrl_pos_moving(void)      { return traj_moving(); }
float   ctrl_pos_traj_vel(void)    { return traj_moving() ? traj_ref_vel() : 0.0f; }
float   ctrl_pos_traj_pos(void)    { return traj_moving() ? traj_step(0.0f) : ctrl_pos_ref(); }
void  ctrl_pos_set_gains(float kp, float ki, float kd) { s_pkp = kp; s_pki = ki; s_pkd = kd; }
void  ctrl_pos_set_ff(float kv, float ka) { s_pkv = kv; s_pka = ka; }
void  ctrl_pos_set_vmax(uint16_t r) { s_pvmax = (int16_t)r; }
void  ctrl_pos_set_db(uint16_t x100) { s_pdb = (int16_t)x100; }
void  ctrl_pos_set_db_enabled(uint8_t en)
{
    s_db_enable = (en != 0u) ? 1u : 0u;
    if(s_db_enable == 0u) { s_pos_hold = 0u; s_hold_out = 0; }
}
uint8_t ctrl_pos_db_enabled(void) { return s_db_enable; }
void  ctrl_pos_set_ilim(float frac) { s_pilim_frac = frac; }
void  ctrl_pos_set_hdir(uint8_t d) { s_hold_dir = d; }
void  ctrl_pos_set_vgate(int16_t rpm) { s_db_vgate = rpm; }
void  ctrl_pos_set_igate(int16_t ma) { s_db_igate = ma; }
void  ctrl_pos_set_ighyst(int16_t ma) { s_db_ighyst = ma; }
void  ctrl_pos_set_hold(int16_t ma)   { s_hold_ma = ma; }
int16_t ctrl_pos_hold_out(void) { return s_pos_hold ? s_hold_out : 0; }
uint8_t ctrl_pos_in_db(void)    { return s_pos_hold; }
float ctrl_pos_kp(void){ return s_pkp; } float ctrl_pos_ki(void){ return s_pki; }
uint16_t ctrl_pos_db(void)   { return (uint16_t)s_pdb; }
int16_t  ctrl_pos_hold(void) { return s_hold_ma; }
uint8_t  ctrl_pos_hdir(void) { return s_hold_dir; }
int16_t  ctrl_pos_vgate(void) { return s_db_vgate; }
int16_t  ctrl_pos_igate(void) { return s_db_igate; }
int16_t  ctrl_pos_ighyst(void) { return s_db_ighyst; }
float    ctrl_pos_ilim(void) { return s_pilim_frac; }
void     ctrl_vel_set_ilim(float frac) { s_vilim_frac = frac; }
float    ctrl_vel_ilim(void)           { return s_vilim_frac; }
void     ctrl_cur_set_ilim(float frac) { s_ilim_frac = frac; }
float    ctrl_cur_ilim(void)           { return s_ilim_frac; }
float ctrl_pos_kd(void){ return s_pkd; } float ctrl_pos_kv(void){ return s_pkv; }
float ctrl_pos_ka(void){ return s_pka; }
uint16_t ctrl_pos_vmax(void){ return (uint16_t)s_pvmax; }
int16_t ctrl_pos_out(void){ return s_pout; }
float   ctrl_pos_fb(void){ return s_pfb; }

volatile uint32_t g_dbg_pos = 0, g_dbg_pos_run = 0;

volatile uint32_t g_pos_cnt = 0;
void ctrl_pos_step(float theta_deg)
{
    #if APP_MODE_DEBUG
    g_pos_cnt++;
#endif
    float err, p, d, u, lim, integ_next, ff, vref_now, acc_now;

    g_dbg_pos++;
    if(s_mode != CTRL_MODE_POSITION) { return; }
    g_dbg_pos_run++;

    /* ---- 轨迹规划: 把 s_pref 按梯形速度曲线推向目标 ----
     * 参照 XL330: 写 Goal Position 时生成曲线, 每周期输出中间参考位置。
     * 下面 s_pref_d / s_pref_dd 的数值微分会自动跟随这条曲线的
     * 速度和加速度, 前馈项因此也是平滑的。 */
    if(traj_moving())
    {
        /* 用 TIM4(1MHz 自由计数)测真实间隔, 不用固定的 CTRL_POS_DT。
         * 原因: 编码器 CRC 校验失败时, TIM3 中断会跳过整个位置环,
         * 实际调用周期比 2ms 长, 用固定dt会让轨迹走慢(实测慢 18%)。 */
        uint32_t now_us = prof_now();
        float dt = (float)(uint32_t)(now_us - s_traj_t_us) * 1.0e-6f;
        s_traj_t_us = now_us;
        if(dt <= 0.0f || dt > 0.05f) { dt = CTRL_POS_DT; }
        s_pref = traj_step(dt);
    }
    else
    {
        s_traj_t_us = prof_now();          /* 轨迹未运行时持续跟踪时基 */
    }

    s_pfb = theta_deg;
    if(!s_enabled || s_fault) { s_pout = 0; ctrl_vel_set_ref(0); return; }

    if(s_psw_state != 0u) { psweep_tick(); }

    /* 角度误差取最短路径。
     * 方向: 实测正占空比 -> 编码器角度减小(电机/编码器方向相反),
     * 所以误差用 theta - ref: 角度偏高(err>0) -> 速度给定为正 -> 角度减小 -> 收敛。
     * 用 ref - theta 会形成正反馈直接跑飞。 */
    err = theta_deg - s_pref;
    /* Dynamixel 不使用"最短路径": 官方文档里 Position Control Mode
     * 只定义了 0~360deg 范围, Extended Position Control Mode 定义
     * 了多圈范围, 都没有最短路径的说法。真实行为就是原始误差
     * (目标 - 当前), 单圈比如从 300deg 去 90deg 会反向走 210deg。
     * 之前折 ±180 是为了"少走冤枉路", 但那会把整圈的误差折成 0,
     * 直接导致多圈定位不动/绕圈, 所以去掉。 */
    /* 参考的速度/加速度(数值微分 + 低通) */
    vref_now = (s_pref - s_pref_last) / CTRL_POS_DT;
    s_pref_last = s_pref;

    if(traj_moving())
    {
        /* 轨迹运行时直接用解析值: 无微分滞后、无二次微分噪声。
         * 前馈(pkv/pka)和死区判定的 |s_pref_d| 都因此更准。 */
        s_pref_d  = traj_ref_vel();
        s_pref_dd = traj_ref_acc();
        s_dprev   = s_pref_d;
    }
    else
    {
        s_pref_d  += (vref_now - s_pref_d) * 0.2f;
    }

    /* 加速度用"上一拍参考速度"求差分, 不能用自身的滤波状态
     * (原写法 (s_pref_d - s_pref_dd)/DT 会形成增益 1000 的正反馈 -> 发散成 NaN) */
    if(!traj_moving())
    {
        acc_now = (s_pref_d - s_dprev) / CTRL_POS_DT;
        s_dprev = s_pref_d;
        s_pref_dd += (acc_now - s_pref_dd) * 0.2f;
    }

    /* 数值保护: 阶跃给定时微分项会产生尖峰, 限幅避免异常 */
    if(s_pref_d  >  50000.0f) { s_pref_d  =  50000.0f; }
    if(s_pref_d  < -50000.0f) { s_pref_d  = -50000.0f; }
    if(s_pref_dd > 1.0e7f)    { s_pref_dd =  1.0e7f; }
    if(s_pref_dd < -1.0e7f)   { s_pref_dd = -1.0e7f; }

    /* ---- 死区: 输出恒定保持电流, 不做闭环 ----
     * 只用积分冻结不够: 实测环路会在 +-0.4 度范围内持续振荡
     * (占空比 +-166, 电流 +-60mA), 因为 0.2 度死区小于振荡幅度,
     * 死区从未生效。
     * 现在改成真正的"死区内切断闭环, 只给一个恒定小电流":
     *   - 电流方向始终指向目标, 把齿面压在一侧
     *   - 幅值 8mA 足够压紧但不推动(20mA 会推过末级齿隙引发新振荡)
     *   - 不做闭环 => 没有极限环
     * 条件里保留"参考静止", 否则拖动滑动条时会被死区挡住跟不上。 */
    /* 死区判定: 误差小于半宽 且 参考静止 且 电机够慢 */
    if(s_db_enable != 0u)
    {
        float db_in = (float)s_pdb * 0.01f;
        uint8_t ref_still = (uint8_t)(fabsf(s_pref_d) < 0.5f);
        uint8_t vel_ok = 1u;

        if(s_db_vgate > 0)
        {
            vel_ok = (uint8_t)(fabsf((float)g_vel_pll * 0.1f) < (float)s_db_vgate);
        }

        /* 电流门限: 用"电流给定"反映负载大小
         *   空载 -> 电流小 -> 允许进死区(防背隙抖动)
         *   有负载 -> 电流大 -> 不进死区(闭环全力保持, 避免偏出死区后反复切换)
         * 带迟滞: 进入要求 |I| < igate, 退出要求 |I| > igate + ighyst */
        if(s_db_igate > 0)
        {
            float ima = fabsf((float)s_ref_ma);
            float i_in  = (float)s_db_igate;
            float i_out = (float)(s_db_igate + s_db_ighyst);

            if(s_pos_hold)
            {
                if(ima > i_out)                { s_pos_hold = 0u; }
            }
            else
            {
                if(ima > i_in) { vel_ok = 0u; }   /* 电流大 -> 本次不允许进入 */
            }
        }

        if(s_pos_hold)
        {
            if((fabsf(err) > db_in) || !ref_still) { s_pos_hold = 0u; }
        }
        else
        {
            if((fabsf(err) < db_in) && ref_still && vel_ok) { s_pos_hold = 1u; }
        }
    }
    else
    {
        s_pos_hold = 0u;
    }

    p = s_pkp * err;
    /* 微分作用在测量值上(不是误差上), 避免阶跃给定时的微分冲击(derivative kick)。
     * 直接用 PLL 测得的转速: 4kHz 更新, 比 500Hz 的位置差分干净得多。
     * g_vel_pll 单位是 rpm x10, Kd 的单位因此是 "rpm 输出 / rpm 转速"。
     *
     * 死区内把 D 项置零: 静止时阻尼没有用处(不抑制任何运动),
     * 但编码器量化噪声(0.022度/计数)经 4kHz 差分后 PLL 转速有 std 2.6rpm 的噪声,
     * 乘 Kd 后与 P 项(误差 0.36度时只有 3.6rpm)同量级甚至更大,
     * 导致电流双向跳变而位置误差方向始终不变。置零后电流方向由 P 项单独决定。 */
    d = s_pos_hold ? 0.0f : (-s_pkd * ((float)g_vel_pll * 0.1f));
    s_plast_err = err;
    g_pos_err = err;

    integ_next = s_pinteg + s_pki * err * CTRL_POS_DT;
    /* 前馈也要取反: 参考角度在增大(pref_d>0)时, 电机速度应为负 */
    ff = -(s_pkv * s_pref_d + s_pka * s_pref_dd);

    /* 用【新】积分判断饱和, 与后面重算输出时保持一致(原来用旧的会差一拍) */
    u   = p + integ_next + d + ff;
    lim = (float)s_pvmax;

    /* 条件积分(死区内完全冻结) */
    if(s_pos_hold)
    {
        /* 死区内不积分, 也不衰减: 保持当前值, 离开死区后从这里继续 */
    }
    else if(u > lim)       { if(err < 0) { s_pinteg = integ_next; } }
    else if(u < -lim)      { if(err > 0) { s_pinteg = integ_next; } }
    else                   { s_pinteg = integ_next; }

    /* 积分限幅 = 输出限幅 * s_pilim_frac。
     * 当前默认 1.0(与输出同宽, 等于不限), 因为:
     *   - 有了轨迹规划, 参考速度连续, 积分不会因目标突变而暴涨
     *   - 有了速度/加速度前馈, 跟踪主要靠前馈, 积分只修残差
     * 若以后发现长时间堵转后松开有冲击, 可调小(0.3~0.6)限制积分权限。 */
    {
        float ilim = lim * s_pilim_frac;
        if(s_pinteg >  ilim) { s_pinteg =  ilim; }
        if(s_pinteg < -ilim) { s_pinteg = -ilim; }
    }

    u = p + s_pinteg + d + ff;
    if(u >  lim) { u =  lim; }
    if(u < -lim) { u = -lim; }
    s_pout = (int16_t)u;

    /* 死区内: 记录预紧电流方向(真正的开环在速度环里做)。
     * 方向可选:
     *   s_hold_dir = 0 : 跟随误差方向(推向目标)
     *   s_hold_dir = 1 : 固定正方向
     *   s_hold_dir = 2 : 固定负方向 */
    if(s_pos_hold)
    {
        if(s_hold_dir == 1)      { s_hold_out = s_hold_ma; }                 /* 固定正 */
        else if(s_hold_dir == 2) { s_hold_out = -s_hold_ma; }                /* 固定负 */
        else if(s_hold_dir == 3) { s_hold_out = (err > 0.0f) ? -s_hold_ma : s_hold_ma; }  /* 与误差反向 */
        else                     { s_hold_out = (err > 0.0f) ? s_hold_ma : -s_hold_ma; }  /* 跟随误差 */
    }
    else { s_hold_out = 0; }

    ctrl_vel_set_ref(u);        /* 交给速度环 */
}

/* ---------------- 2 kHz 速度环 ----------------
 * 串级结构: 速度环输出电流给定, 交给内层电流环执行。
 * 单位: 输入 rpm x10, 输出 mA。2 kHz 调用(见 CTRL_VEL_DT)。
 */
#define CTRL_VEL_DT   1.0e-3f

volatile uint32_t g_vel_cnt = 0;
void ctrl_vel_step(int16_t omega_x10)
{
    #if APP_MODE_DEBUG
    g_vel_cnt++;
#endif
    float fb, err, p, u, lim, integ_next;

    if(s_mode != CTRL_MODE_VELOCITY && s_mode != CTRL_MODE_POSITION) { return; }
    /* 【关键修复】速度/电流模式下必须清掉位置环的死区标志。
     * 否则从位置模式切过来时 s_pos_hold 可能残留为 1, 后果:
     *   1) s_vinteg 永不更新(被 if(!s_pos_hold) 拦住) — 实测积分冻结在 -20304mA;
     *   2) 输出被替换成固定的预紧电流 s_hold_out, 速度环形同虚设;
     *   3) 表现就是"稳态误差怎么调 Ki 都不减小"。
     * 死区是位置环的概念, 位置环不运行时它必须为 0。 */
    if(s_mode != CTRL_MODE_POSITION) { s_pos_hold = 0u; }

    s_vfb = omega_x10;
    if(!s_enabled || s_fault) { s_vout = 0; s_ref_ma = 0; return; }

    if(s_vsw_state != 0u) { vsweep_tick(); }

    /* 符号已在 sens_pll_step() 里统一(正转速 = 正占空比方向), 这里直接用 */
    fb = (float)omega_x10 * 0.1f;
    err = s_vref - fb;

    p          = s_vkp * err;
    /* 速度误差方向翻转(换向)时清掉积分。
     *
     * 夹紧式抗饱和在饱和时把积分夹成 "lim - p": 正向时 p=-150、u 饱和在
     * -2000, 于是 integ 被写成 -1850(这笔"欠债"是为了维持饱和输出被迫写进去的)。
     * 换向后 p 变成 +1200, 但 integ 还是 -1150 左右, 直接把新方向的驱动抵消掉,
     * 输出只剩 +50mA —— 这就是"反向时电流给定起不来、速度上不去"的直接原因。
     * 积分泄放速率是 s_vki*err*DT = 6*40*0.002 = 0.48/次, 泄掉 1150 要 4.8 秒,
     * 所以整个反向过程都被它拖着。
     *
     * 实测(换向前后): 正向 err=-5, 输出 -200mA; 反向 err=+40, 输出只有 +50mA。
     * 换向瞬间清零后, 反向立刻能拿到 p=+1200mA 的驱动。
     */
    {
        /* 【换向检测改用"给定值的符号", 不用带噪的误差】
         * 清零的初衷: 真实换向时把灌满的积分清掉, 否则新方向的驱动被抵消。
         * 原实现用 err 的符号翻转判断, 但 err = vref - fb 含反馈纹波,
         * 稳态纹波有 ±5rpm, 于是误差符号在零附近反复穿越 -> 积分被反复清零
         * -> 永远建立不起消除稳态误差所需的偏置 -> 实测平均偏差 6.6%。
         * 改用 s_vref(速度给定)的符号:
         *   - 速度模式: s_vref 就是 Goal Velocity, 只有主机写才变, 纹波无关;
         *   - 位置模式: s_vref 是位置环输出, 平滑; 且死区内 s_vinteg 本来
         *     就会被无条件清零, 所以静止时不受影响。
         * 加 3rpm 门限, 避免给定在零附近小幅变化时反复触发。 */
        static float   s_vlast_ref = 0.0f;
        static uint8_t s_vinit     = 0u;
        float r = s_vref;
        if(!s_vinit) { s_vlast_ref = r; s_vinit = 1u; }
        else
        {
            if((r > 0.0f) != (s_vlast_ref > 0.0f) &&
               (fabsf(r) > 3.0f || fabsf(s_vlast_ref) > 3.0f))
            {
                s_vinteg = 0.0f;
            }
            s_vlast_ref = r;
        }
    }

    integ_next = s_vinteg + s_vki * err * CTRL_VEL_DT;
    /* 输出电流限幅就用调参值 s_vimax。
     * Current Limit(38) 只做"保护阈值", 不参与这里的限幅 ——
     * 用户的需求是"超过限值就报错停机", 不是"温柔地限制扭矩"。
     * 所以调低 Current Limit 的效果是: 负载需要的电流一旦超过它,
     * 持续 1 秒后 fault_trip() 停机, 而不是把扭矩压下来继续跑。 */
    lim = (float)s_vimax;

    /* ---- 积分限幅(标准形式) ----
     *
     * 原来这里用的是"夹紧式抗饱和":
     *     u = p + integ_next;
     *     if(u >  lim) { integ_next =  lim - p; }
     *     if(u < -lim) { integ_next = -lim - p; }
     * 当 p 远大于 lim 时, 它会把积分写成 lim-p 这样的巨值。换向瞬间正是如此:
     * fb 还在旧方向(-50rpm)而 s_vref 已翻正(+55) -> err=105 -> p=3150,
     * 于是 integ 被写成 -1150(实测最坏到过 -12200, 远超 s_vimax=2000)。
     * 之后误差变小、p 回落, u 又落回限幅带内, 抗饱和不再触发,
     * 这笔欠债只能靠 s_vki*err*DT(约 0.5/次)慢慢泄放 —— 要好几秒。
     * 这就是"运动中换向后速度起不来"的真正原因:
     * 反向时 P 项明明是正的, 却被这笔负积分抵消掉, 输出只剩几十 mA。
     *
     * 现在改成标准限幅: 积分只做 ±(lim * s_vilim_frac) 的硬边界。
     * 默认比例 0.5, 即积分最多贡献一半输出, 剩下一半余量永远留给 P 项,
     * 这样误差一变号, P 项就拉得回来。输出仍然照常限幅到 ±lim。 */
    {
        float ilim = lim * s_vilim_frac;
        if(integ_next >  ilim) { integ_next =  ilim; }
        if(integ_next < -ilim) { integ_next = -ilim; }
    }
    /* 位置环在死区内时冻结速度积分: 速度积分器会慢慢累积转速误差,
     * 直到突然克服静摩擦冲一下, 是保持残余抖动的来源之一。 */
    if(!s_pos_hold)
    {
        s_vinteg = integ_next;
    }

    u = p + s_vinteg;

    if(u >  lim) { u =  lim; }
    if(u < -lim) { u = -lim; }
    s_vout = (int16_t)u;
    s_ref_ma = s_vout;

    /* ---- 死区: 完全开环, 只给预紧电流 ----
     * 手拨实验和实测都表明: 死区内只有固定预紧电流时最稳。
     * 任何形式的"部分闭环"(包括边界层线性混合)都会在死区边缘
     * 重新引入 P 项, 把抖动区间撑大, 因此不做混合, 直接硬切。 */
    if(s_pos_hold)
    {
        float hold = (float)s_hold_out;
        s_vinteg = 0.0f;             /* 积分器清零, 不能抵消预紧 */
        if(hold >  lim) { hold =  lim; }
        if(hold < -lim) { hold = -lim; }
        s_vout = (int16_t)hold;
        s_ref_ma = s_vout;
    }

}

/* ---------------- 10 kHz 电流环 ---------------
 *
 * 并联式 PI: u = Kp·e + ∫Ki·e·dt
 *
 * 抗积分饱和(条件积分):
 *   输出饱和时, 只允许积分往"退出饱和"的方向走;
 *   同时积分器本身也做限幅, 防止长时间饱和后积累过大。
 */
void ctrl_step(void)
{
    int16_t fb, err;
    float   p, u, integ_next;
    float   lim;

    #if APP_MODE_DEBUG
    g_dbg_isr++;
#endif
    {
        uint32_t _t0 = prof_now();

    /* 采样只给幅值(恒正), 方向由当前驱动方向决定:
     *   IN1 给 PWM -> 正转 -> 电流记为正
     *   IN2 给 PWM -> 反转 -> 电流记为负
     * 用上一次输出 s_out 的符号作为当前方向, 0 时保持上次方向。 */
    {
        /* 直接用显式公式, 不走 adc_to_ma(): 实测该内联函数在此处只返回 mV
         * 没有乘 2, 导致环路反馈只有真实值的一半(REF=30 实际输出 60mA). */
        /* Q4 定点平均 -> mA: q/16 才是 ADC 码, 用 (q*3300)/(4095*16) 一步算完,
         * 保留亚码分辨率(0.1mA), 低电流时环路反馈更平滑 */
        /* Q4 值最大 65536, ×3300 = 2.16e8, 在 int32 范围内, 不需要 64 位 */
        /* 原式 (q4*3300)/65520 的整数除法改为定点: 3300/65520 ≈ 3302/65536 */
        /* s_cur_avg 以“未校准 ADC 中点 2048”为 Q4 基线；电流零点校准
         * 已把幅值调成零点为 0。先把基线减掉再换成 mA。原来用
         * q4*3302>>16 - 1650 的写法在零点会留下 2mA（1651-1650），
         * 与传感器实际零点无关，会让校准后的 Present Current 仍然报 2。 */
        int32_t cur_q4 = (int32_t)sens_cur_avg_q4() - (int32_t)(2048u * 16u);
        int32_t mag;
        if(cur_q4 < 0) { cur_q4 = 0; }
        mag = ((cur_q4 * 3302) >> 16) * 2;
        /* 慢衰减(brake)下低边检流只在驱动段有电流、刹车段为 0,
         * 整周期 |x-2048| 的平均值 = D*I = 母线平均电流。
         * 电流环直接以母线电流做反馈, 不需要占空比补偿。 */
        if(mag >  3300) { mag =  3300; }
        if(mag < -3300) { mag = -3300; }
        /* 方向取驱动器最近一次非零输出的方向(IN1 还是 IN2 给 PWM) */
        s_dir = motor_dir();
        fb = (int16_t)((s_dir > 0) ? mag : -mag);
        /* 【把电流反馈换回"环路域"】
         * motor_dir() 给的是【物理驱动方向】, 而电流给定 s_ref_ma 来自
         * s_out 所在的【环路域】。DriveMode=1 时输出在 ctrl_step 末尾被
         * 反转了一次, 两个域之间就差了符号:
         *   环路给定 > 0 -> 物理占空比 < 0 -> 物理电流 < 0
         *   -> err = ref - fb 反而变大 -> 正反馈 -> 电流饱和到 ±2000mA。
         * 实测现象: DriveMode=1 静止时 vref/fb 都只有 ±30rpm(幅度很小),
         * 电流却打到 ±2000mA 以上; 而 DriveMode=0 时电流只有 3mA。
         * 所以这里按 Drive Mode 把反馈也翻一次, 使电流环的
         * "给定 - 反馈" 始终在同一坐标系里比较。 */
        if(g_drive_dir != 0u) { fb = (int16_t)(-fb); }
    }

    /* 保护在所有模式下都生效(含 PWM 直接模式) */
    protect_step(fb);

    /* 一阶 IIR 低通: fc ≈ -ln(1-α)·fs/(2π), fs ≈ 20.3 kHz
     * 所有模式都跑, 这样 PWM 直接模式也能看到平滑后的值 */
    if(s_lp >= 0.999f) { s_fb_lp = (float)fb; }
    else               { s_fb_lp += ((float)fb - s_fb_lp) * s_lp; }

    s_fb_ma = (int16_t)(s_fb_lp + ((s_fb_lp >= 0.0f) ? 0.5f : -0.5f));
    if(s_fault)
    {
#if APP_MODE_DEBUG
#if APP_MODE_DEBUG
        { uint32_t _d = PROF_DT(_t0, prof_now());
          g_pf[0]++; g_pf[1] += _d;
          if(_d > g_pf[2]) { g_pf[2] = _d; } }
#endif
#endif
        s_out = 0; return;
    }

    if(s_mode != CTRL_MODE_CURRENT && s_mode != CTRL_MODE_VELOCITY && s_mode != CTRL_MODE_POSITION)
    {
        /* PWM(DUTY) 模式: 每拍把目标占空比施加出去。
         * 不能只依赖写入时那一次推送 —— 扭矩关着写目标会被丢弃。 */
        int16_t d = 0;
        if(s_mode == CTRL_MODE_DUTY && s_enabled) { d = s_goal_duty; }
        s_out = d;
        if(s_enabled) { motor_out(d); }
        else          { motor_coast(); }   /* 扭矩关闭 -> 保持滑行, 不被本分支覆盖回刹车 */
        { uint32_t _d = PROF_DT(_t0, prof_now());
          g_pf[0]++; g_pf[1] += _d;
          if(_d > g_pf[2]) { g_pf[2] = _d; } }
        return;
    }

    if(s_sw_state != 0u)
    {
        /* 扫频中用"直流偏置 + 正弦"覆盖外部设定 */
        s_ref_ma = (int16_t)(SWEEP_BIAS_MA + sweep_tick());
    }

    fb  = (int16_t)(s_fb_lp + ((s_fb_lp >= 0.0f) ? 0.5f : -0.5f));

    err = (int16_t)(s_ref_ma - fb);

    s_fb_ma  = fb;
    s_err_ma = err;

    if(!s_enabled)
    {
        s_out = 0;
        return;
    }

    #if APP_MODE_DEBUG
    g_dbg_active++;
#endif

    p          = s_kp * (float)err;          /* 比例项 */
    u          = (p + s_integ) * s_kff;      /* 前馈后的实际占空比 */
    lim        = (float)s_limit;

    /* 抗饱和: 夹紧式。
     * 旧做法是"饱和时冻结积分", 但冻结前积累的积分值可以很大(只被 ±lim 夹住),
     * 一旦退出饱和就要很久才泄放 -> 参考不可达时出现来回打满的极限环。
     * 现在直接把积分夹到"刚好让输出等于限幅"的值, 退出饱和立即跟上。 */
    integ_next = s_integ + s_ki * (float)err * CTRL_DT_S;

    /* ---- 标准积分限幅(与位置环/速度环统一) ----
     *
     * 原来这里用的是"夹紧式抗饱和":
     *     u = (p + integ_next) * s_kff;
     *     if(u >  lim) { integ_next =  lim / s_kff - p; }
     *     if(u < -lim) { integ_next = -lim / s_kff - p; }
     * 当 p 远大于 lim/kff 时, 它会把积分写成"-p + lim/kff"这样的巨值;
     * 之后误差变小、p 回落, u 落回限幅带内, 抗饱和不再触发,
     * 这笔欠债就只能靠 s_ki*err*DT 慢慢泄放, 表现为"反向时电流起不来"。
     * 速度环之前就是栽在这个写法上(实测积分到过 -12200), 这里一并改掉。
     *
     * 单位说明: u = (p + integ) * kff, 所以 p 和 integ 都是
     * "母线电压补偿【前】的占空比", 输出限幅 lim 在补偿前的等效值是 lim/kff。
     * 积分限幅 = 该等效值 * s_ilim_frac(默认 0.5), 保证积分最多只能贡献一半输出,
     * 剩下的余量留给 P 项, 这样误差一变号积分就拉得回来。
     * kff 异常(kff≈0)时退化为按 lim 计算, 此时输出本来就接近 0, 不影响。 */
    {
        float base = (s_kff > 1e-6f) ? (lim / s_kff) : lim;
        float ilim = base * s_ilim_frac;
        if(integ_next >  ilim) { integ_next =  ilim; }
        if(integ_next < -ilim) { integ_next = -ilim; }
    }
    s_integ = integ_next;

    /* 重新计算输出并限幅 */
    u = (p + s_integ) * s_kff;
    if(u >  lim) { u =  lim; }
    if(u < -lim) { u = -lim; }

    s_out = (int16_t)u;

    /* Drive Mode bit0 = 方向反转。
     * 编码器源头已经取反(见 ch32v20x_it.c), 这里必须把输出也取反 ——
     * 只反转编码器会让位置环变成正反馈(输出正 -> 反转后的角度反而增大
     * -> 误差变大 -> 输出更大), 实测直接跑飞。
     * 两边同时反转后, 环路的负反馈极性保持不变, 而物理转向与
     * Present Position 的增减方向都反过来 —— 这正是 Direction 位的语义。 */
    {
        extern volatile uint8_t g_drive_dir;
        if(g_drive_dir != 0u) { s_out = (int16_t)(-s_out); }
    }

    motor_out(s_out);

    {
#if APP_MODE_DEBUG
        { uint32_t _d = PROF_DT(_t0, prof_now());
          g_pf[0]++; g_pf[1] += _d;
          if(_d > g_pf[2]) { g_pf[2] = _d; } }
#endif
    }
    }
}

/* ---- Shutdown(63) / 错误位 / 电压限值 的访问器 ----
 * 放在文件末尾, 保证引用的静态变量都已声明。 */
void    ctrl_set_shutdown(uint8_t mask) { s_shutdown_mask = mask; }
uint8_t ctrl_shutdown(void)             { return s_shutdown_mask; }
void    ctrl_set_volt_limits(uint16_t vmin10, uint16_t vmax10)
{
    s_vmin_10 = (int32_t)vmin10;
    s_vmax_10 = (int32_t)vmax10;
}
uint8_t ctrl_err_bits(void)      { return s_err_bits; }
uint8_t ctrl_trip_latched(void)  { return s_trip_latched; }

/* REBOOT 指令调用: 清掉停机锁存, 重新允许使能 */
void ctrl_clear_fault(void)
{
    s_fault        = 0;
    s_trip_latched = 0u;
    s_err_bits     = 0u;
    s_ovl_cnt      = 0;
    s_integ        = 0.0f;
    s_out          = 0;
    motor_coast();
}
void     ctrl_set_temp_limit(uint16_t t10) { s_temp_limit_x10 = (int32_t)t10; }

/* PWM Slope(62) 访问器 */
void    ctrl_set_pwm_slope(uint8_t raw) { s_pwm_slope_raw = (int32_t)raw; }
uint8_t ctrl_pwm_slope(void)            { return (uint8_t)s_pwm_slope_raw; }
