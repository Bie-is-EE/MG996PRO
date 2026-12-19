#ifndef __STREAM_H
#define __STREAM_H

#include "ch32v20x.h"

/* 二进制流帧(12 字节, 小端):
 *   [0]   0xA5
 *   [1]   0x5A
 *   [2]   seq
 *   [3:4] adc_cur   u16  电流原始 ADC(0..4095)
 *   [5:6] ang_raw   u16  编码器 14 位角度(0..16383)
 *   [7:8] duty      i16  PWM 占空比(-1000..1000)
 *   [9:10] temp_x10 i16  温度 ×10(°C)
 *   [11]  XOR 校验(字节 0..10)
 *
 * 波特率 115200 下, 500 Hz × 12B = 6000 B/s(约 52% 占用)。
 */

void    stream_init(void);       /* 使能 USART2 接收中断 + 环形缓冲 */
void    stream_rx_isr(void);     /* 供 USART2 中断服务程序调用 */
void    stream_tx_dma_isr(void); /* 供 DMA1_CH4 中断调用 */     /* 供 USART2 中断服务程序调用 */

/* 统一下行解析:
 *   0xA5 开头 -> 二进制帧: A5 | cmd | len | payload[len] | xor(cmd^len^payload)
 *   其它字节   -> 单字符命令
 * 返回: 0=无事件  1=收到一帧  2=收到单字符(写入 *legacy) */
uint8_t stream_poll_event(uint8_t *legacy, uint8_t *cmd, uint8_t *payload, uint8_t *len);

/* 命令字 */
#define CFG_MODE      0x01
#define CFG_ENABLE    0x02
#define CFG_REF       0x03
#define CFG_LIMIT     0x04
#define CFG_KP        0x05
#define CFG_KI        0x06
uint8_t stream_poll_cmd(void);   /* 非阻塞读取一个命令字节, 无则返回 0 */

/* 命令通道诊断计数器 */
extern volatile uint32_t g_rx_bytes;   /* USART2 收到字节数 */
extern volatile uint32_t g_rx_drop;    /* 环形缓冲丢弃字节数 */
extern volatile uint32_t g_rx_ore;
extern volatile uint32_t g_cmd_ok;    /* 在 main.c 定义 */     /* USART2 溢出错误次数 */   /* 非阻塞读取一个命令字节, 无则返回 0 */

void    stream_tx_flush(void);     /* 立即发出未满块并等待完成 */
void    stream_send_sweep_point(uint8_t idx, uint16_t f, int16_t gain, int16_t ph);
void    stream_send_vel(int16_t pll, int16_t dif, uint16_t theta, int16_t err100);
void    stream_send_vbus(uint32_t mv, uint16_t kff_x1000);
void    stream_send_burst_point(uint16_t idx, uint16_t adc);
void    stream_send_frame(uint8_t seq, uint16_t adc_filt, uint16_t adc_raw,
                          uint16_t ang, int16_t duty, int16_t temp_x10);
/* 目标值低频帧(100Hz): A5 5F pref(2) vref(2) xor, 共 7 字节 */
void    stream_send_target(uint16_t pref_x100, int16_t vref_x10);
  /* 参数回传帧(用于确认参数是否生效): A5 60 <n 个 int16> xor */
  #define STREAM_PARAM_N    42u   /* 参数回传帧的 int16 个数(与上位机 PARAM_N 对齐) */
  void    stream_send_params(const int16_t *p, uint8_t n);

/* 突发采集整块上传: A5 5B | n(u16) | n×u16 小端 | XOR */
void    stream_send_burst(const uint16_t *buf, uint16_t n);

#endif
