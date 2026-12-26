#ifndef __SENSOR_H
#define __SENSOR_H

#include "ch32v20x.h"

/* ===================================================================
 * ADC 分工:
 *   ADC1 —— 电流 PA0/IN0, 由 TIM3_TRGO 硬件触发 + DMA1_Channel1 循环搬运
 *   ADC2 —— 温度 PA7/IN7、母线电压 PA1/IN1, 软件触发轮询(低频)
 *
 * MT6701 编码器: 硬件 SPI1 (PA4=CS, PA5=SCK, PA6=MISO), PA7 保留给 ADC
 * =================================================================== */

#define BURST_MAX   1024      /* 突发采集样本数(2049 字节, 约 44 个 PWM 周期) */

/* ---- 电流(ADC1, 定时器触发 + DMA) ---- */
void     sens_cur_init(void);
uint16_t sens_cur_adc(void);              /* 最近一点的电流幅值(ADC域, >=2048) */
uint16_t sens_cur_adc_avg(void);          /* 一周期(23点)幅值平均, ISR 预计算 */
void     sens_cur_avg_isr(void);          /* TIM3 更新中断里调用(40kHz) */
void     sens_cur_hold(void);             /* 环路执行时快照一次 */
uint32_t sens_cur_avg_q4(void);           /* 环路用: Q4 定点平均(0.1mA 分辨率) */

/* 出厂校准：电流零点（ADC 中点及其零电流整流底噪） */
void     sens_cur_set_zero_q4(uint16_t zero_q4, uint16_t mag_zero_q4);
void     sens_cur_cal_start(void);
uint8_t  sens_cur_cal_done(void);
uint8_t  sens_cur_cal_get(uint16_t *zero_q4, uint16_t *mag_zero_q4);
void     sens_cur_cal_abort(void);

/* ---- 突发采集: 连续转换 + DMA, 采完自动恢复触发模式 ---- */
int      sens_burst_capture(uint16_t *buf, uint16_t n);

/* ---- 温度 / 母线电压(ADC2) ---- */
void     sens_temp_init(void);
uint16_t sens_temp_raw(void);
uint16_t sens_temp_raw_avg(uint8_t n);
uint16_t sens_adc2_read(uint8_t ch);
uint16_t sens_adc2_read_avg(uint8_t ch, uint8_t n);
float    sens_temp_mv(uint16_t raw);
float    sens_temp_ohm(uint16_t raw);
float    sens_temp_celsius(uint16_t raw);

/* ---- MT6701 SSI 编码器 ---- */
void     sens_enc_init(void);
void     sens_enc_dma_selftest(void);  /* SPI+DMA 单次传输自检 */
extern volatile uint32_t g_enc_blk, g_enc_dma, g_enc_dma_tc, g_enc_dma_err;
void     sens_enc_start(void);       /* 启动一次后台采样 */
void     sens_enc_dma_isr(void);     /* DMA 完成中断调用 */
uint8_t  sens_enc_dma_ok(void);
uint32_t sens_enc_last(void);
/* ---- 速度估计 ---- */
int16_t  sens_vel_step(uint16_t theta14);   /* 差分+一阶低通, rpm x10 */
void     sens_vel_set_fc(float hz);         /* 低通截止频率 */
float    sens_vel_alpha(void);
float    sens_vel_fc(void);                 /* 当前低通截止频率 Hz(参数上报) */
int16_t  sens_pll_step(uint16_t theta14);
extern volatile uint32_t g_pll_cnt;   /* 调试: PLL 调用计数 */

/* 由 TIM3 中断(1kHz)更新, 主循环只读 */
extern volatile uint32_t g_enc_cache;
extern volatile uint8_t  g_enc_ok;
extern volatile uint32_t g_enc_good;   /* 编码器 CRC 成功次数 */
extern volatile uint32_t g_enc_bad;    /* 编码器 CRC 失败次数 */
extern volatile int16_t  g_vel_pll;
extern volatile uint16_t g_vel_th;
extern volatile int16_t  g_vel_raw;
int16_t  sens_pll_step_dt(uint16_t theta14, float dt);  /* dt 用真实经过时间 */
int16_t  sens_vel_diff(uint16_t theta14);   /* 40 步差分对照, rpm x10 */
void     sens_vel_set_bw(float hz);         /* 设置 PLL 带宽 */
float    sens_pll_bw(void);                 /* 当前 PLL 带宽 Hz(参数上报) */
float    sens_pll_theta(void);
float    sens_pll_err(void);
uint32_t sens_enc_read_raw(void);
uint32_t sens_enc_read32(void);        /* 诊断: 32 位原始帧 */

static inline uint16_t sens_enc_angle(uint32_t raw) { return (uint16_t)((raw >> 10) & 0x3FFF); }
static inline uint8_t  sens_enc_mg(uint32_t raw)    { return (uint8_t)((raw >> 6) & 0x0F); }
static inline uint8_t  sens_enc_crc(uint32_t raw)   { return (uint8_t)(raw & 0x3F); }

uint8_t  sens_enc_crc_calc(uint32_t raw);
uint8_t  sens_enc_crc_ok(uint32_t raw);
void     sens_enc_cont_test(void);

#endif
