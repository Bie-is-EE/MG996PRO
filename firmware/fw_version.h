#ifndef __FW_VERSION_H
#define __FW_VERSION_H

/* 固件版本：DXL Firmware Version(6)，单字节，范围 1..255。
 * OTA 镜像末尾的元数据由构建脚本从本值生成；烧入工具不再接受版本号。 */
#define MG_FW_VERSION 2u

#endif
