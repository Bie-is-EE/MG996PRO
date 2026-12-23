#ifndef __MOTOR_H
#define __MOTOR_H

#include "ch32v20x.h"

/* ===================================================================
 * 子板功能(依据 V0.2 改版原理图, 2026-11)
 *
 * 【V0.2 只改了两处】
 *   ① 驱动芯片 TC2466H -> AT8236
 *   ② ADC0_IS 增加 RC 滤波: R12=100Ω + C14=100nF (fc = 15.9kHz)
 *   检流电阻同步 50mΩ -> 25mΩ
 *
 * 电机驱动 U1 AT8236 (ESOP8, 6A峰值/4A连续, PWM ≤100kHz):
 *   IN1 (pin3) ← TIM3_CH3 (PB0)
 *   IN2 (pin2) ← TIM3_CH4 (PB1)
 *   VM  (pin5) = 电机电源
 *   OUT1/OUT2 (pin6/8) → 经 L1/L2 → 电机 M1
 *   ISEN (pin7) → R2 = 25mΩ → PGND   (低边回流检流)
 *   VREF (pin4) = R6(3.4k)/R9(1k) 分压 = 0.75V (设定峰值电流)
 *
 *   真值表: IN1=PWM, IN2=0  -> 正转(固件采用)
 *           IN1=0,   IN2=PWM -> 反转
 *           IN1=1,   IN2=1   -> 刹车
 *           IN1=0,   IN2=0   -> 滑行(Hi-Z, 快衰减)
 *
 * 电流检测 U2 INA181A1IDBVR(增益 20):
 *   IN+ = R2 上端(ISEN 侧), IN- = PGND
 *   OUT → R12(100Ω) → ADC0_IS(PA0), C14(100nF) 对地
 *   Vout = 1.65V + 20 * I * 0.025Ω = 1.65V + 0.5 V/A, 量程约 ±3A
 *
 * 注意: 低边检流测的是"下桥臂电流", 与 PWM 相位强相关:
 *   导通段 = 电机电流(符号=驱动方向); 续流段 = 桥内环流(约0)
 *   -> ADC 采样点必须落在导通段中点
 *
 * TTL 总线 U3 SN74LVC1T45DBVR:
 *   A(pin3) = USART1_TX (PA9, 半双工单线), R5=4.7k 上拉到 3.3V
 *   B(pin4) = TTL_DATA (5V)
 *   DIR(pin5) = UART_DIR (PB11)    DIR=1 发送(A→B), DIR=0 接收(B→A)
 * =================================================================== */

/* ---- 电机 ---- */
#define MOTOR_PWM_ARR   3599        /* 中心对齐: TIM3 时钟 144MHz/(2*3600)=20kHz */
#define MOTOR_TRIG_CCR  8           /* 采样触发点: 谷底前 8 个计数(~83ns) */

void     motor_init(void);
void     motor_set(int16_t duty_pm);
void     motor_coast(void); /* 关断全桥(IN1=IN2=0): 电机滑行(高阻), 用于扭矩关闭状态 */
int8_t   motor_dir(void);   /* +1=IN1(正转), -1=IN2(反转) */
int16_t  motor_duty(void);  /* 最近一次设定的占空比(-1000~1000) */
void     motor_set_freq(uint16_t khz);   /* PWM 频率切换: 1/5/10/20 kHz */   /* -1000 ~ +1000, 正=正向 */

/* ---- 电流检测 ---- */
float    motor_current_a(uint16_t adc_raw);  /* 返回安培,正负代表方向 */

/* ---- TTL 总线(Dynamixel 半双工) ---- */
void     bus_init(uint32_t baud);  /* 初始化后 DIR 默认接收；发送函数自行切 TX */
void     bus_set_baud(uint32_t baud);
void     bus_send(const uint8_t *buf, uint16_t len);
void     bus_send_raw(const uint8_t *buf, uint16_t len);  /* 保持发送态, 用于遥测流 */
void     bus_drain_dxl(void);
void     bus_drain_dxl_nolock(void);
void     bus_idle_irq(uint8_t en);
void     bus_send_slave_reply(const uint8_t *buf, uint16_t len);
void     bus_send_and_rx(const uint8_t *buf, uint16_t len);  /* 发完切回接收(从站应答用) */
void     bus_echo_enable(uint8_t en);
void     bus_test_send(void);
void     bus_dma_init(void);
void     bus_dma_start(const uint8_t *buf, uint16_t len);
void     bus_dma_rx_start(void);
void     bus_set_slave_mode(void);   /* 切从站模式: 默认接收态 + 启动 RX DMA */
void     bus_set_rdt(uint16_t v);
void     bus_set_fps(uint32_t v);
uint8_t  bus_echo_on(void);
void     bus_echo_rx(uint8_t b);
void     bus_echo_poll(void);
void     bus_rx_byte(uint8_t b);
void     bus_idle_drain(void);
uint8_t bus_drain_byte(uint8_t *c);   /* 只取字节, 不喂内部状态机 */
void     bus_echo_service(void);
extern volatile uint32_t g_bt_rx, g_bt_tx, g_bt_bad;
uint16_t bus_recv(uint8_t *buf, uint16_t maxlen, uint32_t timeout_ms);

/* 心跳指示灯 (PA8) */
void     led_set(uint8_t on);

/* 发一个 Dynamixel PING, 返回收到的字节数(0=无响应) */
uint16_t bus_ping(uint8_t id, uint8_t proto, uint8_t *resp, uint16_t maxlen);

#endif
