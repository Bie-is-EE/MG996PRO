/******************************************************************************
 * MG996Pro OTA 共享定义
 *
 * Flash 布局（代码使用 0x0000xxxx 零等待别名，物理擦写地址加 0x08000000）:
 *   0x00000000 - 0x00001FFF  8KB    Bootloader
 *   0x00002000 - 0x000020FF  256B   App 描述页（提交标记）
 *   0x00002100 - 0x0000EFFF  ~51KB  App 代码
 *   0x0000F000 - 0x0000FFFF  4KB    配置追加日志（保持不动）
 *
 * OTA 走 USART1 TTL 总线，Bootloader 使用 4Mbps 轻量裸协议。
 * App 运行态通过 DXL 写 OTA_TRIGGER_ADDR 触发进入 Bootloader。
 ******************************************************************************/
#ifndef __OTA_H
#define __OTA_H

#include <stdint.h>

/* ---- 地址布局 ---- */
#define OTA_HEADER_ADDR        0x00002000u
#define OTA_HEADER_ADDR_FLASH  0x08002000u
#define OTA_APP_ADDR           0x00002100u
#define OTA_APP_ADDR_FLASH     0x08002100u
#define OTA_APP_MAX_SIZE       0x0000CF00u
#define OTA_PAGE_SIZE          256u
#define OTA_HEADER_SIZE        256u

/* ---- 描述页 / 标识 ---- */
#define OTA_HEADER_MAGIC       0x544F474Du   /* "MGOT" */
#define OTA_HEADER_VERSION     1u
#define OTA_HW_ID              996u         /* 与 DXL Model Information 一致 */
#define OTA_BOOT_VERSION       0x0101u      /* v1.01：1 Mbps + 版本取自镜像元数据 */

/* ---- App 侧触发 / 备份寄存器标志（DR1/DR2 留给 FACTORY_RESET 闪灯） ---- */
#define OTA_TRIGGER_ADDR       159u
#define OTA_BKP_MAGIC1         0x4F54u       /* 'OT' */
#define OTA_BKP_MAGIC2         0x4154u       /* 'AT' */

/* ---- 轻量裸协议 ---- */
#define OTA_SYNC0              0xA5u
#define OTA_SYNC1              0x5Au
#define OTA_RESP_FLAG          0x80u
#define OTA_PROTO_VERSION      1u
#define OTA_MAX_FRAME_PAYLOAD  260u         /* BEGIN 20B / DATA 4+256B */
#define OTA_DATA_PAYLOAD_LEN   (4u + OTA_PAGE_SIZE)

#define OTA_CMD_HELLO          0x01u
#define OTA_CMD_BEGIN          0x02u
#define OTA_CMD_DATA           0x03u
#define OTA_CMD_END            0x04u
#define OTA_CMD_ABORT          0x05u
#define OTA_CMD_REBOOT         0x06u

/* 响应首字节状态 */
#define OTA_STATUS_OK          0u
#define OTA_STATUS_BAD_CMD     1u
#define OTA_STATUS_BAD_FRAME   2u
#define OTA_STATUS_BAD_STATE   3u
#define OTA_STATUS_BAD_SIZE    4u
#define OTA_STATUS_BAD_HW      5u
#define OTA_STATUS_BAD_OFFSET  6u
#define OTA_STATUS_FLASH_ERR   7u
#define OTA_STATUS_CRC_ERR     8u

typedef struct
{
    uint32_t magic;
    uint32_t header_version;
    uint32_t hw_id;
    uint32_t app_version;
    uint32_t app_size;
    uint32_t app_crc32;
    uint32_t header_crc32;
    uint32_t flags;
    uint8_t  reserved[OTA_HEADER_SIZE - 32u];
} ota_header_t;

typedef struct
{
    uint32_t hw_id;
    uint32_t app_version;
    uint32_t app_size;
    uint32_t app_crc32;
    uint32_t flags;
} ota_begin_t;

/* OTA App .bin 末尾的固件元数据。Bootloader、上位机和 App 都从这里取版本；
 * 烧入工具不再接受外部版本号。 */
#define OTA_APP_META_MAGIC     0x5641474Du  /* 内存字节 "MGAV" */
#define OTA_APP_META_SIZE      32u
typedef struct
{
    uint32_t magic;
    uint32_t version;
    uint32_t hw_id;
    uint32_t flags;
    uint32_t reserved[4];
} ota_app_meta_t;

#endif /* __OTA_H */
