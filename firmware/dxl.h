#ifndef __DXL_H
#define __DXL_H

#include "ch32v20x.h"

/* ===================================================================
 * Dynamixel 2.0 从站
 *
 * 帧格式:
 *   指令: FF FF FD 00 | ID | LEN_L LEN_H | INST | PARAM... | CRC_L CRC_H
 *   状态: FF FF FD 00 | ID | LEN_L LEN_H | INST(0x55) | ERR | PARAM... | CRC_L CRC_H
 *   LEN = 从 LEN 字段(2 字节)起, 含 INST 与全部 PARAM; 不含 ID 和 CRC
 *   CRC16: poly 0x8005, init 0x0000, LSB first
 *
 * 仅支持 Protocol 2.0, 不实现 1.0。
 * =================================================================== */

/* 指令集 */
#define DXL_INST_PING            0x01
#define DXL_INST_READ            0x02
#define DXL_INST_WRITE           0x03
#define DXL_INST_REG_WRITE       0x04
#define DXL_INST_ACTION          0x05
#define DXL_INST_FACTORY_RESET   0x06
#define DXL_INST_REBOOT          0x08
#define DXL_INST_CONTROL_TABLE_BACKUP 0x20
#define DXL_INST_MG_FACTORY_CAL  0x60
#define DXL_INST_SYNC_READ       0x82
#define DXL_INST_SYNC_WRITE      0x83
#define DXL_INST_BULK_READ       0x92
#define DXL_INST_BULK_WRITE      0x93

/* MG996Pro 出厂校准扩展指令(0x60)的子命令 */
#define DXL_MGCAL_GET            0x01
#define DXL_MGCAL_RUN            0x02
#define DXL_MGCAL_CLEAR          0x03
#define DXL_MGCAL_FLAG_INVERT    0x01

/* 广播 ID */
#define DXL_BROADCAST_ID         0xFE

/* Factory Reset 成功后，备份寄存器里留给下次启动的 4 次闪灯标记 */
#define DXL_FRESET_BLINK_MAGIC1  0xA55Au
#define DXL_FRESET_BLINK_MAGIC2  0x5AA5u

/* 错误码(官方 Protocol 2.0, 单字节, bit7 = Alert) */
#define DXL_ERR_RESULT_FAIL      0x01u
#define DXL_ERR_INSTRUCTION      0x02u
#define DXL_ERR_CRC              0x03u
#define DXL_ERR_DATA_RANGE       0x04u
#define DXL_ERR_DATA_LENGTH      0x05u
#define DXL_ERR_DATA_LIMIT       0x06u
#define DXL_ERR_ACCESS           0x07u
#define DXL_ERR_ALERT            0x80u

/* 控制表地址(仅列出本步用到的, 完整表见 docs/DYNAMIXEL_PLAN.md) */
#define DXL_ADDR_MODEL_NUMBER    0
#define DXL_ADDR_MODEL_INFO      2
#define DXL_ADDR_FIRMWARE        6
#define DXL_ADDR_ID              7
#define DXL_ADDR_BAUD_RATE       8
#define DXL_ADDR_RETURN_DELAY    9
#define DXL_ADDR_DRIVE_MODE      10
#define DXL_ADDR_OP_MODE         11
#define DXL_ADDR_PROTOCOL_TYPE   13
#define DXL_ADDR_TORQUE_ENABLE   64
#define DXL_ADDR_TEMP_LIMIT       31
#define DXL_ADDR_CURRENT_LIMIT    38
#define DXL_ADDR_SHUTDOWN         63
#define DXL_ADDR_STATUS_RETURN_LEVEL 68
#define DXL_ADDR_BUS_WATCHDOG     98
#define DXL_ADDR_LED             65
#define DXL_ADDR_STATUS_RL       68

void     dxl_init(void);
void     dxl_poll(void);
void     dxl_idle_drain(void);           /* 主循环每圈调用: 收 */
void     dxl_tx_poll(void);        /* 主循环每圈调用: 发 */
uint8_t  dxl_get_id(void);
uint8_t  dxl_active(void);   /* 1 = 从站在跑(占用 DMA 环) */
uint32_t dxl_frame_count(void);    /* 收到的完整帧数(调试用) */
uint32_t dxl_bad_crc(void);        /* CRC 错误数 */
uint32_t dxl_unknown_inst(void);   /* 未知指令数 */
uint32_t dxl_rx_bytes(void);
uint32_t dxl_tx_queued(void);
uint32_t dxl_tx_sent(void);
#define DXL_LOG_N 64
extern uint8_t  g_log_id[DXL_LOG_N];
extern uint8_t  g_log_inst[DXL_LOG_N];
extern uint8_t  g_log_len[DXL_LOG_N];
extern uint8_t  g_log_n;
extern uint8_t  g_log_done;
extern uint32_t g_log_extra;
#define DXL_RAW_N 256
extern uint8_t  g_raw_buf[DXL_RAW_N];
extern uint16_t g_raw_n;
extern uint16_t g_raw_pos;
extern uint32_t g_raw_total;
extern volatile uint16_t g_rd_addr, g_rd_len;
extern volatile uint32_t g_rd_cnt;       /* 从总线收到的原始字节数 */

#endif
