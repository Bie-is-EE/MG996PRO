#ifndef __MG_CAL_H
#define __MG_CAL_H

#include <stdint.h>

/* 出厂校准记录：
 *   - 编码器方向反转（磁铁翻面）
 *   - 电流检测零点（ADC 中点）
 * 记录保存在控制表备份页的高地址保留槽内，与用户 Control Table
 * Backup 槽分开；Backup Ready(147) 只反映用户备份，不反映本记录。
 * 出厂校准通过 DXL 扩展指令 0x60 操作，不占用控制表寄存器。 */

uint8_t  mg_cal_init(void);
uint8_t  mg_cal_save(uint8_t invert, uint16_t cur_zero_q4,
                     uint16_t cur_zero_mag_q4);
uint8_t  mg_cal_clear(void);

uint8_t  mg_cal_valid(void);
uint8_t  mg_cal_invert(void);
uint16_t mg_cal_cur_zero_q4(void);
uint16_t mg_cal_cur_zero_mag_q4(void);

/* 供编码器 ISR 使用：上电加载后的生效方向 */
extern volatile uint8_t g_mg_enc_invert;

#endif
