#include "dxl.h"
#include "motor.h"
#include "ctrl.h"
#include "prof.h"
#include "ota.h"
#include "fw_version.h"
#include "sensor.h"
#include "mg_cal.h"
#include <stdio.h>
#include <string.h>

/* DXL_DEBUG=1: 通过 USART2(115200) 打印收发帧, 便于正式版调试 */
#ifndef DXL_DEBUG
#define DXL_DEBUG 0

/* 1 = 跳过 CRC 校验(诊断用, 分析 Wizard 的 CRC 算法) */
#define DXL_SKIP_CRC 0

/* 1 = 原样回显(诊断), 0 = 正常状态包 */
#define DXL_ECHO_TEST 0
#endif

/* ===================================================================
 * Dynamixel 2.0 从站 —— 第 1 步: 协议框架 + PING + READ(只读寄存器)
 * =================================================================== */

/* ---- 身份信息(只读) ---- */
#define DXL_MODEL_NUMBER   1200u    /* 与 XL330-M288 相同, Wizard 会自动套用其控制表 */
#define DXL_MODEL_INFO     996u     /* 项目标识 */
#define DXL_FW_VERSION     ((uint8_t)MG_FW_VERSION)
#define DXL_PROTOCOL_TYPE  2u       /* 仅 Protocol 2.0 */

/* ---- 电流环自定义 RAM 参数（地址 156~161） ----
 * 与遥测参数帧的电流环单位一致，便于上位机/示波器和 DXL 自定义寄存器对照：
 *   CUR_KP  = 原始值 ×0.001  (默认 2000 -> 2.000 duty/mA)
 *   CUR_KI  = 原始值 ×0.1    (默认 6000 -> 600.0)
 *   CUR_LPF = 原始值 ×0.0001 (默认 400  -> α=0.04)
 * 寄存器是 RAM 参数，写入立即生效，重启恢复默认；超出范围时由控制层夹紧。 */
#define DXL_CUR_KP_ADDR    156u
#define DXL_CUR_KI_ADDR    158u
#define DXL_CUR_LPF_ADDR   160u
#define DXL_CUR_KP_MAX     10000u   /* Kp = 10.000 */
#define DXL_CUR_KI_MAX     30000u   /* Ki = 3000.0 */
#define DXL_CUR_LPF_MIN    100u     /* α = 0.0100 */
#define DXL_CUR_LPF_MAX    10000u   /* α = 1.0000 */

static uint16_t dxl_cur_kp_code(void)
{
    float v = ctrl_kp() * 1000.0f;
    if(v < 0.0f) { v = 0.0f; }
    if(v > (float)DXL_CUR_KP_MAX) { v = (float)DXL_CUR_KP_MAX; }
    return (uint16_t)(v + 0.5f);
}

static uint16_t dxl_cur_ki_code(void)
{
    float v = ctrl_ki() * 10.0f;
    if(v < 0.0f) { v = 0.0f; }
    if(v > (float)DXL_CUR_KI_MAX) { v = (float)DXL_CUR_KI_MAX; }
    return (uint16_t)(v + 0.5f);
}

static uint16_t dxl_cur_lpf_code(void)
{
    float v = ctrl_lpf() * 10000.0f;
    if(v < (float)DXL_CUR_LPF_MIN) { v = (float)DXL_CUR_LPF_MIN; }
    if(v > (float)DXL_CUR_LPF_MAX) { v = (float)DXL_CUR_LPF_MAX; }
    return (uint16_t)(v + 0.5f);
}

/* ---- 运行参数(第 2 步之后可以写) ---- */
static volatile uint8_t s_id     = 1u;
static volatile uint8_t s_baud   = 6u;      /* 6 = 4 Mbps */

/* ---- 统计 ---- */
static volatile uint32_t s_frames = 0, s_badcrc = 0, s_unknown = 0;
static volatile uint32_t s_tx_queued = 0, s_tx_sent = 0;

/* 诊断: 记录收到的帧(ID/指令/LEN), 供分析 Wizard 扫描内容 */
#define DXL_LOG_N 64
uint8_t  g_log_id[DXL_LOG_N];
uint8_t  g_log_inst[DXL_LOG_N];
uint8_t  g_log_len[DXL_LOG_N];
uint8_t  g_log_n = 0;

uint8_t  g_log_done = 0;
uint32_t g_log_extra = 0;   /* 超过 64 帧后的额外帧数 */

/* 诊断: 原始字节日志(记录前 256 个字节, 不管能不能组成帧) */
#define DXL_RAW_N 256
uint8_t  g_raw_buf[DXL_RAW_N];
uint16_t g_raw_n = 0;
uint16_t g_raw_pos = 0;
uint32_t g_raw_total = 0;

/* 诊断: 最后一次 READ 请求的地址/长度 */
volatile uint16_t g_rd_addr = 0, g_rd_len = 0;
volatile uint32_t g_rd_cnt = 0;
static volatile uint8_t  s_active = 0u;   /* 1 = 从站已初始化, 占用 DMA 环 */
static volatile uint32_t s_rxbytes = 0;   /* 从总线收到的原始字节数 */

/* ---- 接收状态机 ---- */
#define DXL_RXBUF_MAX 64
static uint8_t  s_rx[DXL_RXBUF_MAX];
static uint8_t  s_rxlen = 0;
static uint8_t  s_hdr   = 0;        /* 已匹配的帧头字节数 */

/* ---- 状态包缓冲 ---- */
/* 接收队列: 单缓冲会被下一帧覆盖。
 * 主站(尤其 Wizard)常连着发「写 xxx」+「读回」, 而 ISR 收完第二帧时
 * 主循环还没处理第一帧, 第一帧就丢了 —— 表现为写没执行(比如 Torque
 * 勾上又掉), 然后重试才成功。改成 4 深队列。 */
#define DXL_RXQ_N       16
static uint8_t  s_rxq[DXL_RXQ_N][DXL_RXBUF_MAX + 4u];
static uint16_t s_rxq_len[DXL_RXQ_N];
static volatile uint8_t s_rxq_head = 0u;
static volatile uint8_t s_rxq_cnt  = 0u;
/* ---------------- 应答队列 ----------------
 * 深度 2: Wizard 连续读/写多个寄存器时, 后一个请求不会覆盖前一个未发的应答。
 * 队满时丢最老的(宁可回最新的, 让主机重发旧的)。
 */
/* 应答队列深度 = 1。
 * 依据: Dynamixel SDK 的 txRxPacket() 是严格"一发一收" —— 发送后
 * 用 while 循环等匹配 ID 的应答, 拿到才返回; 主机的 port.is_using
 * 标志也保证同一端口不会并发收发。返回前主机不会发下一条指令。
 * 因此队列里永远最多只有 1 条待发应答, 16 槽纯属浪费(4160 字节 RAM),
 * 而且多槽会引入"某条应答被延迟/覆盖"的不确定性。
 * 只有 Return Delay Time 需要一个暂存位置来实现非阻塞延迟。 */
/* 应答队列深度。
 * 深度 1 时: 只要下一个请求在上一个应答的 Return Delay(默认 500us) 之前到达,
 * 队列已满就会丢掉旧应答 -> 主站报 COMM_RX_TIMEOUT(-3001)。
 * 实测: 连续发 5 个 READ、间隔 0.3ms -> 只回 1 个; 间隔 1ms -> 全部回。
 * 上位机(Wizard)连续拖动角度指针时会高频交替"写目标/读位置",
 * 间隔在亚毫秒级, 深度 1 必然大面积丢包。
 * 4 个槽位足以覆盖"一个应答还在 RDT 等待期、又来了 3 个请求"的情况,
 * 同时比最早的 16 槽省 3/4 的 RAM。 */
/* 【应答队列】
 * 正式协议(Dynamixel 2.0)本身【不需要队列】: 主站是"发一个请求、等一个应答"
 * 的单发单收模型, 排队的应答反而可能与总线上其他设备/主站的下一条命令
 * 相互撞车(半双工单线)。
 * 深度 1 就够正常通信用了 —— 它仅用于让"应答还在 Return Delay 等待期时
 * 又收到一个请求"的极端情况不至于把应答覆盖掉。
 * 实测: 队列深度 1 与 8 在 SDK 式一发一收下都是 200/200 成功, 无差别;
 * 只有在主站流水线式连发(间隔 < 1ms)时深度才会体现作用。
 * 这里保持 1: 简单、符合协议语义。加深仅作为调试/抓包时的临时手段。 */
#define DXL_TXQ_N        1
#define DXL_TXQ_SLOT     288
static uint8_t  s_txq[DXL_TXQ_N][DXL_TXQ_SLOT];
static uint16_t s_txq_len[DXL_TXQ_N];
static volatile uint8_t s_txq_head = 0u;   /* 最老待发槽 */
static volatile uint8_t s_txq_cnt  = 0u;
/* 额外的错峰发送最早时刻(g_tim2_ticks, 50us/tick).
 * 不能把额外延时直接加到 s_txq_ts: 16 位 TIM4 微秒计数下，未来时刻会让
 * (now - ts) 变成巨大的无符号差值，从而立刻发送而不是等待。 */
static volatile uint32_t s_txq_due[DXL_TXQ_N];

/* µs 级时基: 用 TIM4 (prof_init 里配成 1MHz 自由计数)。
 * 注意: 不能用 rdcycle —— CH32V203 (青稞 V4, RV32IMAC) 没有实现这个可选
 * CSR, 执行到会陷入异常导致板子跑飞/复位。之前用它做非阻塞延时时,
 * 一收到 PING 就崩, Dynamixel Wizard 因此完全扫不到设备。
 * TIM4 是 16 位, 65.536ms 回绕, 无符号减法可正确处理。 */
static uint16_t s_txq_ts[DXL_TXQ_N];       /* 入队时刻(TIM4->CNT, us) */

static inline uint16_t dxl_now_us(void)
{
    return (uint16_t)(TIM4->CNT);
}

/* Return Delay Time = 250 x 2us = 500us */
#define DXL_RDT_US       500u

/* ==================== 掉电保存的配置区 ====================
 * 用片内 Flash 最后一个 4KB 扇区(0x0000F000)模拟 EEPROM。
 * CH32V20x 擦除粒度 4KB/扇区; 整页分成 20 个 204B 槽位追加保存,
 * 槽位写满后才擦除整页。
 * 这些都属于 EEPROM 区, 写入要求 Torque Enable=0(ROM Lock)。
 * 但主机可能在去抖/落盘期间重新上力矩，因此真正保存前还要确认 Torque=0；
 * 保存期间收到 Torque Enable=1 会延后到落盘结束，擦写前再次强制确认关闭输出。 */
/* 【重要】CH32V20x 的 Flash 有两套映射:
 *   0x00000000 起 = 代码执行用的别名
 *   0x08000000 起 = 擦写操作必须使用的地址(SDK 的 FLASH 示例全用这个)
 * 用 0x0000xxxx 去擦写时 FLASH_ErasePage/FLASH_ProgramWord 会返回
 * FLASH_COMPLETE 但数据不落地 —— 实测落盘状态恒为 4(回读不符)。
 * 读取回读可以用 0x00000000 别名, 但擦写必须用 0x08000000。 */
#define DXL_CFG_ADDR      0x0800F000u
#define DXL_CFG_MAGIC     0x584C4432u       /* "2DLX": 多槽追加日志格式 */
#define DXL_CFG_PAGE_SIZE 0x1000u           /* CH32V20x 擦除粒度 4KB */
/* CH32V20x 擦除后字读取值不是 0xFFFFFFFF, 而是固定的 0xE339E339。 */
#define DXL_CFG_ERASED_WORD 0xE339E339u

#define DXL_EEPROM_LEN   64u                 /* EEPROM 区 = 地址 0~63 */

typedef struct {
    uint32_t magic;                          /* 最后写入的提交标记 */
    uint32_t seq;                            /* 保存序号, 跨页擦除继续递增 */
    uint32_t crc;
    uint8_t  ct[DXL_EEPROM_LEN];             /* 整个 EEPROM 区的原始字节 */
    uint8_t  ext[128];                       /* 预留给后续配置字段(保持擦除态) */
} dxl_cfg_t;                                 /* 204 字节 = 51 个 32 位字 */

typedef char dxl_cfg_size_check[(sizeof(dxl_cfg_t) == 204u) ? 1 : -1];

#define DXL_CFG_WORDS   (sizeof(dxl_cfg_t) / 4u)             /* 51 */
#define DXL_CFG_SLOTS   (DXL_CFG_PAGE_SIZE / sizeof(dxl_cfg_t)) /* 20, 剩余 16B */

typedef char dxl_cfg_slots_check[(DXL_CFG_SLOTS == 20u) ? 1 : -1];

/* ==================== 控制表备份区 ====================
 * 0x0800E000~0x0800EFFF 专门保存 Control Table Backup(0x20) 快照。
 * 与配置日志页(0xF000)分开：配置日志满页擦除、Factory Reset、OTA 都不应
 * 破坏备份；备份格式和字节偏移也不依赖配置日志的 204B 槽格式。
 * 页内使用 2 个 256B 交错槽；单槽用 256B fast page erase/program，
 * 写失败或掉电时另一槽仍保留上一份有效备份。 */
/* 注意: 页末 0xEE00/0xEF00 两个槽保留给 mg_cal.c 的出厂校准记录，
 * 增加用户备份槽时不能占用这两槽。 */
#define DXL_BACKUP_ADDR          0x0800E000u
#define DXL_BACKUP_SLOT_SIZE     0x100u
#define DXL_BACKUP_SLOTS         2u
#define DXL_BACKUP_MAGIC         0x504B424Du     /* 内存字节 "MBKP" */
#define DXL_BACKUP_VERSION       1u
#define DXL_BACKUP_PAYLOAD_LEN   156u
#define DXL_BACKUP_CRC_COVER     252u            /* 最后 4 字节是 CRC 字段 */

/* payload 内的固定布局，由 Backup/Restore 两端共享。
 * 0..63    EEPROM 全部 64 字节
 * 64..67   Velocity PI (76..79)
 * 68..73   Position PID (80..85)
 * 74..77   Feedforward (88..91)
 * 78..85   Profile Acc/Vel (108..115)
 * 86..141  Indirect Addresses 1..28 (168..223)
 * 142..155 自定义参数 148..161（含新增电流环参数）
 * 该布局一旦变更必须提升 DXL_BACKUP_VERSION。 */
#define BK_OFF_EEPROM      0u
#define BK_OFF_VEL_GAINS   64u
#define BK_OFF_POS_GAINS   68u
#define BK_OFF_FF          74u
#define BK_OFF_PROFILE     78u
#define BK_OFF_INDIRECT    86u
#define BK_OFF_CUSTOM      142u

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t payload_len;
    uint32_t seq;
    uint8_t  payload[DXL_BACKUP_PAYLOAD_LEN];
    uint8_t  reserved[84];          /* 填充到 252B，保持兼容留白 */
    uint32_t crc32;                 /* 覆盖前 252 字节 */
} dxl_backup_t;

typedef char dxl_backup_size_check[(sizeof(dxl_backup_t) == DXL_BACKUP_SLOT_SIZE) ? 1 : -1];

typedef struct {
    uint8_t  valid;          /* 1 = 找到一个 CRC 有效的记录 */
    uint8_t  valid_count;    /* 当前页中 CRC 有效的记录数 */
    uint16_t latest_slot;    /* 最新有效槽位; 0xFF = 无有效记录 */
    uint16_t next_slot;      /* 下一个可写槽位; == DXL_CFG_SLOTS 表示页满 */
    uint32_t latest_seq;     /* 最新有效记录的序号 */
} dxl_cfg_log_t;

static dxl_cfg_log_t s_cfg_log = { 0u, 0u, 0xFFu, 0u, 0u };
static volatile uint8_t s_reboot_req = 0u;   /* 1 = REBOOT(0x08) 待执行 */
static volatile uint8_t s_ota_reboot_req = 0u; /* 1 = 进 Bootloader 的 OTA */
static volatile uint8_t s_factory_reset_req = 0u; /* 1 = 等配置落盘后自动重启 */
static volatile uint8_t s_restore_eeprom_reboot_req = 0u; /* 1 = Restore EEPROM 已落盘，待重启 */
static volatile uint8_t s_backup_ready = 0u;      /* Backup Ready(147) */
static volatile uint8_t s_cfg_dirty = 0u;
/* 最近一次落盘结果: 0=未写过 1=成功 2=擦除失败 3=写入失败
 * 4=写入回读不符 5=擦除后回读仍非擦除态 */
static volatile uint8_t s_cfg_result = 0u;
/* 落盘重试计数。失败时保留 dirty 让下次重试, 但必须有上限 ——
 * 否则一次写入失败就会让主循环每圈都擦一次 Flash(40ms),
 * 设备完全卡死, 而且几秒钟就把 Flash 擦爆。 */
static volatile uint8_t s_cfg_retry = 0u;
/* 落盘去抖: 最后一次 EEPROM 改动时刻(ms)。
 * 实测每次落盘(擦除+写入+回读校验)要 ~103ms, 而 SDK 的包超时只有 ~34ms,
 * 若收到写就立刻擦, 主机的下一条 EEPROM 写必然超时(Wizard 保存多参数时会连环报错)。
 * 所以等配置稳定 200ms 再落盘: 主机连写 N 个参数全程只有 RDT 延迟,
 * 停手后一次性写一次 Flash —— 既避免超时, 又减少擦写次数。 */
#define DXL_CFG_SETTLE_MS   200u
static volatile uint16_t s_cfg_dirty_ms = 0u;
static volatile uint8_t s_drive_mode = 0u;   /* Drive Mode(10) 原值, 供 bit3 判断 */
/* 正在擦写 Flash 时，运行期 Torque Enable=1 不能直接执行；先记下意图，
 * 等本次落盘结束后再真正使能。bit0=需要使能，bit1=位置模式需要重基准。 */
static volatile uint8_t s_cfg_saving = 0u;
static volatile uint8_t s_cfg_torque_pending = 0u;

/* ---- REG_WRITE(0x04) / ACTION(0x05) ----
 * REG_WRITE 先把指令"登记"起来, ACTION 再触发执行。
 * 用途: 主机把多个舵机的目标都登记好, 最后用一条【广播 ACTION】让它们同时启动。 */
static uint8_t  s_reg_valid = 0u;
static uint16_t s_reg_addr  = 0u;
static uint16_t s_reg_len   = 0u;
static uint8_t  s_reg_data[16];

/* ---- Startup Configuration(60) ----
 * bit0 = 上电自动使能(Torque On)
 * bit1 = 上电从备份区恢复 RAM
 * 取值 0..3；bit1 不再被误当作自动使能。 */
static volatile uint8_t s_startup_cfg = 0u;
static volatile uint8_t s_secondary_id = 255u;
/* 当前请求是否发给 Secondary ID: 不回状态包, 且不能写 EEPROM */
static volatile uint8_t s_req_secondary = 0u;
static volatile uint8_t s_suppress_status = 0u;
/* ---- P3: Bus Watchdog(98) ----
 * 0 = 关闭; 1~127 = 超时时间 n x 20ms。
 * 超过设定时间没收到有效指令 -> 掉扭矩(并可在 Hardware Error 里体现)。 */
/* 看门狗时基: TIM2 是 20kHz 的 32 位计数器(50us/tick), /20 得到毫秒。
 * 不能用 prof_now() —— 那是 16 位 TIM4, 65ms 就回绕, 撑不住秒级超时。 */
extern volatile uint32_t g_tim2_ticks;
/* 毫秒时基用 ISR 维护的 16 位计数(见 ch32v20x_it.c):
 * 回绕完全规整, (now - last) 的差值在回绕时依旧正确。 */
extern volatile uint16_t g_ms_ticks;
#define DXL_WD_NOW_MS()   (g_ms_ticks)
static volatile uint8_t  s_wd_val     = 0u;
static volatile uint16_t s_wd_last_ms = 0u;
volatile uint8_t         g_wd_tripped = 0u;
#define DXL_CFG_RETRY_MAX  3u
/* Flash 落盘结果内部状态：0=还没写过 1=成功 2=擦除失败 3=写入失败 4=回读不符 */

static void dxl_cfg_load(void);             /* 实现在文件末尾 */
static void dxl_reset_goal_limits(void);   /* 实现在文件末尾 */
static void dxl_reapply_opmode(void);      /* 实现在文件末尾 */
static void dxl_indirect_defaults(void);   /* 实现在下面 */
static void dxl_backup_init(void);         /* 扫描备份页，初始化 Backup Ready */
static void dxl_backup_restore_ram(void);  /* Startup Configuration bit1 */
static uint8_t dxl_backup_write_current(void);
static uint8_t dxl_backup_restore_eeprom(void);
extern int32_t enc_rebase_multiturn(void);    /* 在 ch32v20x_it.c */

/* 位置类模式(3/4/5)统一使用【连续】位置反馈, 避免回绕歧义;
 * Present Position(132) 的显示仍由 dxl_position_now() 按模式处理
 * (模式3 回绕成 0~4095, 模式4/5 线性)。 */
static uint8_t dxl_is_position_mode(uint8_t op)
{
    return (uint8_t)((op == 3u || op == 4u || op == 5u) ? 1u : 0u);
}

/* 重基准连续位置, 并把位置环目标也偏移同样的角度 ——
 * 否则"先设目标再使能"时目标会被重基准带到很远的地方。 */
static void dxl_rebase_keep_ref(void)
{
    int32_t d = enc_rebase_multiturn();
    if(d != 0) { ctrl_pos_shift_ref((float)d * 360.0f / 4096.0f); }
}
static void dxl_safe_startup_goals(void);  /* 实现在文件末尾 */

void dxl_init(void)
{
    /* 先应用 Flash 里保存的配置(ID/波特率/OpMode 等) */
    dxl_cfg_load();
    dxl_backup_init();
    s_rxlen  = 0;
    s_hdr    = 0;
    s_frames = 0;
    s_badcrc = 0;
    s_unknown = 0;
    s_active = 1u;
    dxl_indirect_defaults();          /* RAM 初值: 官方 Indirect Address 1..28 = 224..251 */

    /* 从站模式: bus_init() 上电默认已是接收态，这里启动环形 RX DMA。 */
    bus_set_slave_mode();

    /* 关键: ctrl_init() 把内部模式初始化成 CTRL_MODE_DUTY(开环),
     * 但本从站的 Operating Mode 寄存器默认是 3(Position Control)。
     * 两者不一致时, 位置环根本不跑 —— 表现就是"烧录后舵机怎么设
     * Goal Position 都不动, 但 Torque/OpMode 读回都正常"。
     * 这里把内部模式对齐到 DXL 的默认值。 */
    ctrl_set_mode(CTRL_MODE_POSITION);
    ctrl_pos_set_multiturn(0u);          /* 默认单圈, 与 Op Mode=3 一致 */

    /* 【关键】上面只是"默认值"。dxl_cfg_load() 已经按 EEPROM 里的
     * Operating Mode(11) 设过控制层模式了, 但紧接着被上面的
     * ctrl_set_mode(CTRL_MODE_POSITION) 覆盖掉了 ——
     * 表现就是: 保存成 PWM/速度/电流模式后重启, 控制表能读回正确的
     * Op Mode(比如 16), 但舵机行为仍是位置模式。
     * 所以这里必须按控制表里的值【再应用一次】。 */
    dxl_reapply_opmode();

    /* 注意顺序: dxl_reset_goal_limits() 内部依赖 s_op_mode(决定用
     * Goal Current 还是 Current Limit 作限幅), 必须在恢复模式之后调用。 */
    dxl_reset_goal_limits();             /* 初始化模式对应的安全 Goal 默认值 */

    /* Startup Configuration(60) bit1: 在模式默认值和增益复位之后、
     * 上电扭矩之前恢复备份 RAM（官方 RAM 项 + 自定义参数）。 */
    if((s_startup_cfg & 0x02u) != 0u) { dxl_backup_restore_ram(); }

    /* 手册: 上电/重启时 Present Position 重置为一圈内的绝对值
     * -> 内部连续位置重基准到当前 th14(此时还没有目标, 无需偏移)。 */
    (void)enc_rebase_multiturn();

    /* Startup Configuration(60) bit0: 只有 bit0=1 才上电使能；bit1 只负责
     * 恢复 RAM，不能顺带把扭矩打开。 */
    if((s_startup_cfg & 0x01u) != 0u)
    {
        /* 【安全】非位置类模式上电自动使能前，仍把可能保留的直接目标
         * (速度/PWM/电流)清零，避免一使能就产生运动。
         * 位置类模式(3/4/5)则安全 —— 目标已对齐当前位置。 */
        dxl_safe_startup_goals();   /* 内部只对非位置模式生效 */
        ctrl_pos_set_ref(ctrl_pos_fb());
        ctrl_set_enable(1u);
    }

    /* 相当于 Dynamixel 上电时 Goal Position 的初值 = Present Position:
     * 只在这里对齐一次, 这样不使能时怎么折腾都不会撞, 而主机先写目标
     * 再使能时目标不会被冲掉。 */
    ctrl_pos_set_ref(ctrl_pos_fb());

    /* 打开 IDLE 中断 —— 这一步和总线回环测试完全一致, 是收全的关键:
     *   1) 帧尾总线空闲时立刻进 ISR, 把 DMA 环里的一整帧排空
     *   2) ISR 里读 STATR/DATAR 会顺带清掉 ORE(溢出)标志;
     *      不读的话 ORE 一旦置位就再也不会清, RX 直接停住
     *      —— 现象就是"只收到前几个字节, 之后全丢" */
    {
        NVIC_InitTypeDef nv = {0};
        USART_ITConfig(USART1, USART_IT_IDLE, ENABLE);
        nv.NVIC_IRQChannel                   = USART1_IRQn;
        nv.NVIC_IRQChannelPreemptionPriority = 1;   /* 低于电流环(0) */
        nv.NVIC_IRQChannelSubPriority        = 0;
        nv.NVIC_IRQChannelCmd                = ENABLE;
        NVIC_Init(&nv);
    }
}

uint8_t  dxl_get_id(void)          { return s_id; }
uint8_t  dxl_active(void)          { return s_active; }
uint32_t dxl_frame_count(void)     { return s_frames; }
uint32_t dxl_bad_crc(void)         { return s_badcrc; }
uint32_t dxl_unknown_inst(void)    { return s_unknown; }
uint32_t dxl_rx_bytes(void)        { return s_rxbytes; }
uint32_t dxl_tx_queued(void)        { return s_tx_queued; }
uint32_t dxl_tx_sent(void)          { return s_tx_sent; }

/* ---------------- CRC16 (Dynamixel 2.0 官方算法) ----------------
 * 与 ROBOTIS DynamixelSDK 的 protocol2_packet_handler::updateCRC 完全一致:
 *   多项式 0x8005, MSB-first, 初值 0x0000
 *   crc_table[256] = {0x0000, 0x8005, 0x800F, 0x000A, ...}
 * 覆盖范围: 从帧头第一个 0xFF 起到 CRC 之前的最后一个字节(包含 FF FF FD 00)。
 * 注意: 早期实现用了反射版(0xA001)且从 ID 开始算, 那是错的 ——
 *       和自写测试脚本"自洽"所以本地测试全过, 但 Dynamixel Wizard 一个都不认。
 */
static uint16_t dxl_crc16_seed(uint16_t seed, const uint8_t *p, uint16_t n)
{
    uint16_t crc = seed;
    uint16_t i, b;
    for(i = 0; i < n; i++)
    {
        crc ^= (uint16_t)((uint16_t)p[i] << 8);
        for(b = 0; b < 8u; b++)
        {
            if(crc & 0x8000u) { crc = (uint16_t)((crc << 1) ^ 0x8005u); }
            else              { crc = (uint16_t)(crc << 1); }
        }
    }
    return crc;
}

static uint16_t dxl_crc16(const uint8_t *p, uint16_t n)
{
    return dxl_crc16_seed(0u, p, n);
}

/* Dynamixel 2.0 帧头, 用于 CRC 计算的起始种子 */
static const uint8_t dxl_hdr[4] = { 0xFFu, 0xFFu, 0xFDu, 0x00u };

/* ---------------- 控制表读取(第 1 步只有只读项) ---------------- */
/* ---------------- 控制表属性 & 写覆盖层 ----------------
 * ct_attr[addr]: bit0 = 该地址已定义(可读), bit1 = 可写。
 * 依据 ROBOTIS e-Manual 的 XL330-M288 控制表(地址/大小/访问权限)生成。
 * 写过的字节存进 s_ct_ovr[] 并用 s_ct_set[] 位图标记, 读时优先返回覆盖值;
 * 没写过的仍走下面那个 switch 的默认值 —— 这样不必把 198 个地址全搬进 RAM。
 */
static const uint8_t ct_attr[256] = {
    0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x00, 0x00, 0x00, 0x03,
    0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x00, 0x00, 0x00, 0x00, 0x03, 0x03, 0x03, 0x03,
    0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x00, 0x00, 0x00, 0x00, 0x03, 0x00, 0x03, 0x03,
    0x03, 0x03, 0x00, 0x00, 0x03, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x03, 0x03, 0x03, 0x03,
    0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x00, 0x00, 0x03, 0x03, 0x03, 0x03, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x03, 0x00, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03,
    0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
    0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
    0x01, 0x01, 0x01, 0x01, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03,
    0x03, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03,
    0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03,
    0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03,
    0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03,
    0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03,
    0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x00, 0x00, 0x00, 0x00,
};

static uint8_t s_ct_ovr[256];        /* 写覆盖值 */
static uint8_t s_ct_set[32];         /* 覆盖标记位图 */

/* Return Delay Time 寄存器(9) 的缓存: 值 x 2us。
 * 放在这里是为了让 dxl_tx_poll 每次不用走那个大 switch。 */
static uint16_t s_rdt_us = 500u;

/* DXL Operating Mode(11) 的当前值。3=Position(单圈) 4=Extended Position(多圈)
 * 5=Current-based Position 0=Current 1=Velocity 16=PWM
 * 位置读回和给定换算都要用区分单圈/多圈。 */
static uint8_t s_op_mode = 3u;

/* g_dxl_ext_pos 的定义放在 ctrl.c(两个版本都编), 这里只引用 */

extern volatile int32_t  g_enc_multi;   /* 多圈累计(14 位计数) */
extern volatile uint16_t g_enc_th14;    /* 最近单圈 14 位角度 */
extern volatile uint32_t g_tim2_ticks;  /* 20kHz 节拍(Realtime Tick 用) */
extern volatile int16_t  g_vel_pll;     /* PLL 速度估计(rpm x10) */
/* 新的 Return Delay 必须等当前应答发完才生效:
 * 若立即生效, 这次写请求的应答就会用新延时发送, 主机会按旧延时算超时,
 * 表现为 "Return Delay Time 只有一定概率改成功"(ID/波特率都稳, 只有它不稳)。 */
static uint8_t  s_rdt_pending = 0u;
static uint16_t s_rdt_next = 0u;
/* 波特率改动必须等应答发完之后再生效, 否则主机收不到回应。
 * 0 = 无待切换; 否则 = 新波特率索引 + 1 */
static uint8_t s_baud_pending = 0u;

static uint8_t ct_is_set(uint16_t a)
{
    return (uint8_t)((s_ct_set[a >> 3] >> (a & 7u)) & 1u);
}

static void ct_mark(uint16_t a)
{
    s_ct_set[a >> 3] = (uint8_t)(s_ct_set[a >> 3] | (uint8_t)(1u << (a & 7u)));
}

static void ct_clr(uint16_t a)
{
    s_ct_set[a >> 3] = (uint8_t)(s_ct_set[a >> 3] & (uint8_t)~(1u << (a & 7u)));
}

/* Indirect Address/Data 的上电默认值(官方 XL330):
 *   Indirect Address 1..28(168..222) = 224..251
 *   Indirect Data 1..28(224..251)    = 0
 * 默认地址指向各自对应的 Indirect Data，官方把它作为普通 RAM 使用；
 * 因此下面的 Indirect Data 读写遇到目标 224~251 时按普通字节存储处理。 */
static void dxl_indirect_defaults(void)
{
    uint8_t k;
    for(k = 0u; k < 28u; k++)
    {
        uint16_t a = (uint16_t)(168u + 2u * k);
        uint16_t v = (uint16_t)(224u + k);
        s_ct_ovr[a]          = (uint8_t)(v & 0xFFu);
        s_ct_ovr[(uint16_t)(a + 1u)] = (uint8_t)(v >> 8);
        ct_mark(a);
        ct_mark((uint16_t)(a + 1u));
        s_ct_ovr[(uint16_t)(224u + k)] = 0u;
        ct_mark((uint16_t)(224u + k));
    }
}

/* 前向声明: dxl_table_get 里会用到(定义在文件后半部分) */
/* Homing Offset(20, i32) 读取: 直接读覆盖字节, 不依赖 ct_read_le(它定义在后面)。
 * 没写过就返回 0。 */
static int32_t dxl_homing(void)
{
    if(!ct_is_set(20u) && !ct_is_set(21u) && !ct_is_set(22u) && !ct_is_set(23u)) { return 0; }
    return (int32_t)((uint32_t)s_ct_ovr[20]
                   | ((uint32_t)s_ct_ovr[21] << 8)
                   | ((uint32_t)s_ct_ovr[22] << 16)
                   | ((uint32_t)s_ct_ovr[23] << 24));
}

static int32_t dxl_position_now(void);

static int32_t ct_read_le(uint16_t addr, uint8_t n);   /* 定义在后面 */

static uint8_t dxl_table_get(uint16_t addr, uint8_t *out)
{
    /* ---- Indirect Data(224~251): 转发到 Indirect Address 指向的地址 ----
     * Indirect Address N(168+2*(N-1)) 存目标地址; 读写 Indirect Data N
     * (224+N-1) 就等于读写那个目标地址。
     * 用途: Sync Read 只能读连续内存, 想把不连续的寄存器(比如位置132
     * 和电流126)一次读回来, 就把它们映射到连续的 Indirect Data 上。
     * 目标地址落在 224~251 时直接读写该 Indirect Data 自己的 RAM 字节,
     * 这样官方默认映射(Indirect Address N = 224+N-1)时数据区就是普通 RAM。 */
    if(addr >= 224u && addr <= 251u)
    {
        uint16_t tgt = (uint16_t)(ct_read_le((uint16_t)(168u + 2u * (addr - 224u)), 2u) & 0xFFFFu);
        uint8_t  v   = 0u;
        if(tgt >= 224u && tgt <= 251u) { *out = s_ct_ovr[tgt]; return 1u; }
        if(tgt < 64u || tgt > 251u)    { *out = 0u; return 1u; }
        (void)dxl_table_get(tgt, &v);
        *out = v;
        return 1u;
    }
    /* Torque Enable(64) 是"实时状态"寄存器, 必须读硬件真实状态而不是写覆盖值。
     * 因为 ctrl 里 fault_trip()(过流/过温) 和 ctrl_set_mode() 都会把
     * s_enabled 清零 —— 如果这里还返回上次写入的值, 主机会看到"已使能"的假象,
     * 表现为 "Torque Enable 有时生效有时不生效"。 */
    if(addr == DXL_ADDR_TORQUE_ENABLE)
    {
        *out = ctrl_enabled() ? 1u : 0u;
        return 1u;
    }

    /* 写过的字节优先(只对已定义且可写的地址生效) */
    if(addr < 256u && (ct_attr[addr] & 1u) && ct_is_set(addr))
    {
        *out = s_ct_ovr[addr];
        return 1u;
    }
    switch(addr)
    {
        case DXL_ADDR_MODEL_NUMBER:      *out = (uint8_t)(DXL_MODEL_NUMBER & 0xFFu);       return 1u;
        case DXL_ADDR_MODEL_NUMBER + 1u: *out = (uint8_t)(DXL_MODEL_NUMBER >> 8);         return 1u;
          case DXL_ADDR_MODEL_INFO:        *out = (uint8_t)(DXL_MODEL_INFO & 0xFFu);        return 1u;
          case DXL_ADDR_MODEL_INFO + 1u:   *out = (uint8_t)((DXL_MODEL_INFO >> 8) & 0xFFu);  return 1u;
          case DXL_ADDR_MODEL_INFO + 2u:   *out = (uint8_t)((DXL_MODEL_INFO >> 16) & 0xFFu); return 1u;
          case DXL_ADDR_MODEL_INFO + 3u:   *out = (uint8_t)((DXL_MODEL_INFO >> 24) & 0xFFu); return 1u;
        case DXL_ADDR_FIRMWARE:          *out = DXL_FW_VERSION;                           return 1u;
        case DXL_ADDR_ID:                *out = s_id;                                     return 1u;
        case DXL_ADDR_BAUD_RATE:         *out = s_baud;                                   return 1u;
        case DXL_ADDR_PROTOCOL_TYPE:     *out = DXL_PROTOCOL_TYPE;                        return 1u;

        /* ---- 以下按 XL330-M288 的初值填, 让 Wizard 能正常显示 ---- */
        case DXL_ADDR_DRIVE_MODE:        *out = 0u;      return 1u;   /* EEPROM 10 */
        case DXL_ADDR_OP_MODE:           *out = 3u;      return 1u;   /* EEPROM 11: Position Control */
        case DXL_ADDR_RETURN_DELAY:      *out = 250u;    return 1u;   /* EEPROM 9: 250 x 2us = 500us */
        case 12u:                        *out = 255u;    return 1u;   /* Secondary ID */
        case 20u: case 21u: case 22u: case 23u:                       /* Homing Offset (i32) */
                                         *out = 0u;      return 1u;
        case 24u: case 25u: case 26u: case 27u:                       /* Moving Threshold */
        {
            /* 单位 0.229 rpm, 默认 13 -> 13 x 0.229 = 2.98 rpm ≈ 3 rpm,
             * 与原来死区转速门限(s_db_vgate=3)对齐。 */
            uint32_t v = (addr == 24u) ? 13u : 0u;
            *out = (uint8_t)((v >> ((addr-24u)*8u)) & 0xFFu);
            return 1u;
        }
        case 31u:                        *out = 70u;     return 1u;   /* Temperature Limit */
        case 32u:                        *out = 85u;     return 1u;   /* Max Voltage 8.5V */
        case 33u:                        *out = 0u;      return 1u;
        case 34u:                        *out = 60u;     return 1u;   /* Min Voltage 6.0V */
        case 35u:                        *out = 0u;      return 1u;
        case 36u:                        *out = 0x75u;   return 1u;   /* PWM Limit 885 */
        case 37u:                        *out = 0x03u;   return 1u;
        case 38u:                        *out = 0x98u;   return 1u;   /* Current Limit 2200 */
        case 39u:                        *out = 0x08u;   return 1u;
        case 40u: case 41u: case 42u: case 43u:                       /* Acceleration Limit */
                                         *out = 0u;      return 1u;
        /* Velocity Limit(44) 默认 1000 = 229rpm: 特意放宽, 保证高母线电压下
         * 速度模式/Wizard 滑块不被过早限制(445 对应 101.9rpm 可能不够);
         * 同时作为位置环输出速度上限(本工程扩展, 见 dxl_reset_goal_limits). */
        case 44u:                        *out = 0xE8u;   return 1u;   /* Velocity Limit 1000 = 229rpm */
        case 45u:                        *out = 0x03u;   return 1u;
        case 46u: case 47u:              *out = 0u;      return 1u;
        case 48u:                        *out = 0xFFu;   return 1u;   /* Max Position 4095 */
        case 49u:                        *out = 0x0Fu;   return 1u;
        case 50u: case 51u:              *out = 0u;      return 1u;
        case 52u: case 53u: case 54u: case 55u:                       /* Min Position 0 */
                                         *out = 0u;      return 1u;
        case 60u:                        *out = 0u;      return 1u;   /* Startup Config */
        case 62u:                        *out = ctrl_pwm_slope(); return 1u;   /* PWM Slope: 读实际值 */
        case 63u:                        *out = 53u;     return 1u;   /* Shutdown */

        /* ---- RAM 区 ---- */
        case 64u:                        *out = 0u;      return 1u;   /* Torque Enable */
        case 65u:                        *out = 0u;      return 1u;   /* LED */
        case 68u:                        *out = 2u;      return 1u;   /* Status Return Level */
        case 69u:                        *out = s_reg_valid; return 1u;   /* Registered Instr */
        case 70u:                                                      /* Hardware Error Status */
        {
            /* bit0 电压 bit2 过温 bit4 电气 shock bit5 过载 —— 由 ctrl 计算,
             * 和 Shutdown(63) 用的是同一组位。bit7(0x80) 是 Alert:
             * 只要有任何错误就置位, 手册要求状态包的 Error 字段也带这个位。 */
            uint8_t e = ctrl_err_bits();
            if(e != 0u) { e |= 0x80u; }
            *out = e;
            return 1u;
        }
        case 76u: case 77u:              *out = (addr==76u)?0x58u:0x02u; return 1u; /* Vel I    6.00 x100 */
        case 78u: case 79u:              *out = (addr==78u)?0xB8u:0x0Bu; return 1u; /* Vel P   30.00 x100 */
        case 80u: case 81u:              *out = (addr==80u)?0x32u:0x00u; return 1u; /* Pos D    0.50 x100 */
        case 82u: case 83u:              *out = (addr==82u)?0xC8u:0x00u; return 1u; /* Pos I    2.00 x100 */
        case 84u: case 85u:              *out = (addr==84u)?0x20u:0x03u; return 1u; /* Pos P    8.00 x100 */
        case 88u: case 89u:              *out = 0u;      return 1u;   /* FF2nd */
        case 90u: case 91u:              *out = 0u;      return 1u;   /* FF1st */
        case 98u:                        *out = 0u;      return 1u;   /* Bus Watchdog */
          /* 【自定义 RAM 参数 148~155，掉电恢复默认，不参与配置落盘】 */
          case 148u:                       *out = ctrl_pos_db_enabled(); return 1u;
          case 149u:                       *out = (uint8_t)ctrl_pos_db(); return 1u;
          case 150u:                       *out = (uint8_t)ctrl_pos_hold(); return 1u;
          case 151u:                       *out = (uint8_t)ctrl_pos_igate(); return 1u;
          case 152u:                       *out = (uint8_t)ctrl_pos_ighyst(); return 1u;
          case 153u:                       *out = (uint8_t)(ctrl_pos_ilim() * 100.0f + 0.5f); return 1u;
          case 154u:                       *out = (uint8_t)(ctrl_vel_ilim() * 100.0f + 0.5f); return 1u;
          case 155u:                       *out = (uint8_t)(ctrl_cur_ilim() * 100.0f + 0.5f); return 1u;
          /* 电流环自定义参数：16 位小端，回读的是控制层当前生效值。 */
          case 156u: { uint16_t v = dxl_cur_kp_code();  *out = (uint8_t)(v & 0xFFu); return 1u; }
          case 157u: { uint16_t v = dxl_cur_kp_code();  *out = (uint8_t)(v >> 8);   return 1u; }
          case 158u: { uint16_t v = dxl_cur_ki_code();  *out = (uint8_t)(v & 0xFFu); return 1u; }
          case 159u: { uint16_t v = dxl_cur_ki_code();  *out = (uint8_t)(v >> 8);   return 1u; }
          case 160u: { uint16_t v = dxl_cur_lpf_code(); *out = (uint8_t)(v & 0xFFu); return 1u; }
          case 161u: { uint16_t v = dxl_cur_lpf_code(); *out = (uint8_t)(v >> 8);   return 1u; }
          /* 【诊断】165~166: DriveMode 反转前的原始编码器角度(0..16383, 小端) */
          case 165u: { extern volatile uint16_t g_enc_raw_th14; *out=(uint8_t)(g_enc_raw_th14&0xFFu); return 1u; }
          case 166u: { extern volatile uint16_t g_enc_raw_th14; *out=(uint8_t)((g_enc_raw_th14>>8)&0xFFu); return 1u; }
          /* 【OTA】167 = 触发进入 Bootloader；读回恒为 0。 */
          case OTA_TRIGGER_ADDR:           *out = 0u; return 1u;

        case 100u: case 101u:            *out = 0u;      return 1u;   /* Goal PWM */
        case 102u: case 103u:            *out = 0u;      return 1u;   /* Goal Current */
        case 104u: case 105u: case 106u: case 107u:                   /* Goal Velocity */
                                         *out = 0u;      return 1u;
        case 108u: case 109u: case 110u: case 111u:                   /* Profile Acc */
                                         *out = 0u;      return 1u;
        case 112u: case 113u: case 114u: case 115u:                   /* Profile Vel */
                                         *out = 0u;      return 1u;
        case 116u: case 117u: case 118u: case 119u:                   /* Goal Position */
                                         *out = 0u;      return 1u;
        case 120u: case 121u:                                          /* Realtime Tick: 单位 1ms */
        {
            /* 手册: "The time span of the real time in milliseconds.
             *        It is increased by 1 every 1ms." 范围 0~32767 后回绕。
             * 时基是 TIM2 中断的 20kHz 计数 g_tim2_ticks, 所以要 /20 得毫秒。
             * (原来直接右移输出原始计数 —— 速度快 20 倍, 且 32 位截断成
             *  16 位后每 3.28 秒就回绕一次, 与手册的 32.767 秒不符。) */
            uint16_t ms = (uint16_t)(g_ms_ticks & 0x7FFFu);   /* 0~32767 后回绕 */
            *out = (uint8_t)((ms >> ((addr-120u)*8u)) & 0xFFu);
            return 1u;
        }
        case 122u:                                                     /* Moving */
        {
            /* 之前直接返回 ctrl_pos_moving(), 那是"轨迹规划器在不在跑"。
             * 但我们是直接写 ctrl_pos_set_ref() 给目标, 从不启动轨迹规划,
             * 所以它恒为 0 —— 主站(Wizard)如果靠这个标志决定何时刷新
             * 位置指针, 就会一直不刷新, 表现成"舵机动完了指针还在原处"。
             * 改成看"目标与当前的角度差是否超过死区"。 */
            /* 按手册改为速度判据:
             *   |Present Velocity(128)| > Moving Threshold(24) -> Moving = 1
             * Present Velocity 单位 0.229 rpm, Moving Threshold 同单位,
             * 所以直接比寄存器原始值。g_vel_pll 是 rpm x10。 */
            int32_t v  = (int32_t)(((float)g_vel_pll * 0.1f) / 0.229f);
            int32_t th = ct_read_le(24u, 4u);
            if(v  < 0)    { v  = -v; }
            if(th < 0)    { th = 0; }
            if(th > 1023) { th = 1023; }
            *out = (uint8_t)((v > th) ? 1u : 0u);
            return 1u;
            return 1u;
        }
        case 123u:                                                    /* Moving Status */
        {
            /* 简化实现: bit0 = 正在运动(轨迹在跑或误差超死区)
             * bit1 = 正在加速 / bit2 = 正在减速, 由轨迹规划的加速度符号给出。 */
            uint8_t st = 0u, mv = 0u;
            if(ctrl_pos_moving()) { st |= 0x04u; }
            (void)dxl_table_get(122u, &mv);               /* 复用 Moving 的定义 */
            if(mv != 0u) { st |= 0x01u; }
            *out = st;
            return 1u;
        }
        case 124u: case 125u:                                          /* Present PWM: 885 = 100% */
        {
            int32_t v = ((int32_t)ctrl_out() * 885) / 1000;
            *out = (uint8_t)(((uint32_t)v >> ((addr-124u)*8u)) & 0xFFu);
            return 1u;
        }
        case 126u: case 127u:                                          /* Present Current: 1 单位 = 1mA */
        {
            int16_t v = ctrl_fb_ma();
            *out = (uint8_t)(((uint16_t)v >> ((addr-126u)*8u)) & 0xFFu);
            return 1u;
        }
        case 128u: case 129u: case 130u: case 131u:                    /* Present Velocity */
        {
            /* XL330 速度单位 = 0.229 rpm; g_vel_pll 单位是 rpm x10
             * -> val = (g_vel_pll/10) / 0.229 = g_vel_pll * 100 / 229 */
            int32_t v = ((int32_t)g_vel_pll * 100) / 229;
            *out = (uint8_t)(((uint32_t)v >> ((addr-128u)*8u)) & 0xFFu);
            return 1u;
        }
        case 132u: case 133u: case 134u: case 135u:                    /* Present Position */
        {
            int32_t v = dxl_position_now();
            *out = (uint8_t)(((uint32_t)v >> ((addr-132u)*8u)) & 0xFFu);
            return 1u;
        }
        case 136u: case 137u: case 138u: case 139u:                   /* Velocity Trajectory */
        {
            /* 轨迹规划器的当前参考速度, 单位 0.229 rev/min */
            float v = ctrl_pos_traj_vel();
            int32_t raw = (int32_t)(v / 0.229f);
            *out = (uint8_t)(((uint32_t)raw >> ((addr-136u)*8u)) & 0xFFu);
            return 1u;
        }
        case 140u: case 141u: case 142u: case 143u:                   /* Position Trajectory */
        {
            /* 轨迹规划器的当前参考位置, 单位 pulse (4096/rev) */
            float d = ctrl_pos_traj_pos();
            int32_t raw = (int32_t)(d * 4096.0f / 360.0f);
            *out = (uint8_t)(((uint32_t)raw >> ((addr-140u)*8u)) & 0xFFu);
            return 1u;
        }
        case 144u: case 145u:                                          /* Present Input Voltage */
        {
            /* 真实母线电压, 单位 0.1V。原来是写死的 6.0V(0x3C) ——
             * 我们明明测了 ctrl_vbus_mv(), 却没报出来。 */
            int32_t mv  = ctrl_vbus_mv();
            int32_t v10 = (mv > 0) ? (mv / 100) : 0;
            if(v10 > 0xFFFF) { v10 = 0xFFFF; }
            *out = (uint8_t)(((uint32_t)v10 >> ((addr-144u)*8u)) & 0xFFu);
            return 1u;
        }
        case 146u:                                                    /* Present Temperature: 1 单位 = 1C */
        {
            /* 原来是写死的 25C。g_temp_x10 是主循环测到的真实温度 x10,
             * 这里换算成整数摄氏度上报。 */
            int32_t t = g_temp_x10;
            if(t < 0) { t = 0; }
            t /= 10;
            if(t > 255) { t = 255; }
            *out = (uint8_t)t;
            return 1u;
        }
        case 147u:                       *out = s_backup_ready; return 1u; /* Backup Ready */

        default:                         *out = 0u;      return 0u;
    }
}

/* ---------------- 发送状态包 ---------------- */
static uint32_t dxl_baud_now(void);

static void dxl_send(uint8_t id, uint8_t err,
                     const uint8_t *param, uint8_t plen)
{
    uint16_t len;
    uint16_t crc;
    uint8_t  i = 0;
    uint8_t  slot;
    uint8_t *s_tx;

    /* 官方 Secondary ID 语义: 发给副 ID 的指令不回状态包。
     * 这里的标志只对当前正在处理的这一帧生效。 */
    if(s_suppress_status != 0u) { return; }

    /* 手册要求: 只要有硬件错误(过压/欠压/过温/过载), 状态包的 Error 字段
     * 就必须带上 Alert Bit(0x80)。原来的错误码(ACCESS/DATA_RANGE/
     * DATA_LENGTH)与 Alert 是"或"关系, 两者可以同时出现。
     * 放在这里统一处理, 所有应答(READ/WRITE/PING/SYNC...)都覆盖到。 */
    if(ctrl_err_bits() != 0u) { err |= 0x80u; }

    /* 队满则丢最老的, 腾出尾槽 */
    if(s_txq_cnt >= DXL_TXQ_N) {
        s_txq_head = (uint8_t)((s_txq_head + 1u) % DXL_TXQ_N);
        s_txq_cnt--;
    }
    slot = (uint8_t)((s_txq_head + s_txq_cnt) % DXL_TXQ_N);

    s_tx = s_txq[slot];
    s_tx[i++] = 0xFFu;
    s_tx[i++] = 0xFFu;
    s_tx[i++] = 0xFDu;
    s_tx[i++] = 0x00u;
    s_tx[i++] = id;

    /* Dynamixel 2.0 状态包(官方文档):
     *   FF FF FD 00 | ID | Len_L Len_H | Instruction(0x55) | ERR | Param1..N | CRC_L CRC_H
     *   LEN = 1(INST) + 1(ERR) + N(PARAM) + 2(CRC) = 4 + N
     *   例(PING, ID=1, Model=0x0406, FW=0x26):
     *   FF FF FD 00 01 07 00 55 00 06 04 26 65 5D
     */
    len = (uint16_t)(1u + 1u + plen + 2u);
    s_tx[i++] = (uint8_t)(len & 0xFFu);
    s_tx[i++] = (uint8_t)(len >> 8);
    s_tx[i++] = 0x55u;              /* INST_STATUS */
    s_tx[i++] = err;                /* 单字节错误码 */

    {
        uint8_t k;
        for(k = 0; k < plen; k++) { s_tx[i++] = param[k]; }
    }
    crc = dxl_crc16(&s_tx[0], (uint16_t)i);   /* CRC 从帧头开始覆盖 */
    s_tx[i++] = (uint8_t)(crc & 0xFFu);
    s_tx[i++] = (uint8_t)(crc >> 8);

    s_txq_len[slot] = i;
    s_txq_ts[slot]  = dxl_now_us();
    s_txq_due[slot] = g_tim2_ticks;
    s_txq_cnt++;
    s_tx_queued++;
}

/* 给最后入队的应答追加额外等待。用于 Sync Read / Bulk Read 的按序号错峰，
 * 以及广播 PING 的按 ID 错峰。等待包含 Return Delay Time，并以 50us tick
 * 上取整；只加一次，不改变普通单播应答的 RDT 精度。 */
static void dxl_tx_delay_us(uint32_t extra_us)
{
    uint8_t  sl;
    uint32_t total;
    uint32_t ticks;

    if((extra_us == 0u) || (s_txq_cnt == 0u)) { return; }
    sl = (uint8_t)((s_txq_head + s_txq_cnt - 1u) % DXL_TXQ_N);
    total = (uint32_t)s_rdt_us + extra_us;
    ticks = (total + 49u) / 50u;
    if(ticks == 0u) { ticks = 1u; }
    s_txq_due[sl] = g_tim2_ticks + ticks;
}

static uint32_t dxl_sync_delay_us(uint16_t len, uint16_t idx)
{
    uint32_t slot_us = ((uint32_t)(11u + len) * 10u * 1000000u) /
                       dxl_baud_now();
    uint32_t spacing = slot_us * 3u / 2u;

    /* 1.5 个包的错峰在 4Mbps 下只有几十微秒；DXL 指令在主循环里处理，
     * 两台设备处理同一帧的起跑时间差可达数百微秒，实测会让相邻 ID 的
     * 状态包重叠。至少留 1ms 间隔，确保顺序与 CRC 稳定。 */
    if(spacing < 1000u) { spacing = 1000u; }
    return (uint32_t)idx * spacing;
}

/* ---------------- 处理一帧 ---------------- */
/* DXL Operating Mode -> 内部 ctrl 模式。0xFF = 不支持 */
static uint8_t dxl_opmode_to_ctrl(uint8_t m)
{
    switch(m)
    {
        case 0u:  return CTRL_MODE_CURRENT;    /* Current Control */
        case 1u:  return CTRL_MODE_VELOCITY;   /* Velocity Control */
        case 3u:  return CTRL_MODE_POSITION;   /* Position Control (单圈) */
        case 4u:  return CTRL_MODE_POSITION;   /* Extended Position (多圈) */
        case 5u:  return CTRL_MODE_POSITION;   /* Current-based Position */
        case 16u: return CTRL_MODE_DUTY;       /* PWM Control */
        default:  return 0xFFu;
    }
}

/* 当前 DXL 位置(4096 = 360°)
 *   单圈模式(3): 0~4095, 直接用单圈 14 位角度 / 4, 不累积误差
 *   扩展模式(4): 用多圈累计值 / 4, 可正可负
 */
/* Homing Offset(20, i32): 编码器零点与"用户 0 点"之差, 单位 1 pulse。
 * 之前这个寄存器只有默认值、没有任何地方使用, 所以"重设 0 点"无效。
 * 语义(与 ROBOTIS 一致):
 *   Present Position = 编码器原始位置 - Homing Offset
 *   内部驱动目标     = Goal Position + Homing Offset */

static int32_t dxl_position_now(void)
{
    int32_t raw, v, h = dxl_homing();
    /* 手册: 模式 4(Extended Position) 和模式 5(Current-based Position)
     * 都支持 ±256 圈 -> 都是多圈, 位置线性不折回。以前只判模式 4,
     * 模式 5 的位置被 %4096 折回: 目标 8079 时 8079%4096=3983,
     * 和起点几乎一样, 看起来像"电机没动", 其实动了。 */
    if(s_op_mode == 4u || s_op_mode == 5u)
    {
        raw = (int32_t)(g_enc_multi / 4);       /* 多圈: 线性, 不折 */
        return raw - h;
    }
    raw = (int32_t)(g_enc_th14 / 4u);
    v = raw - h;
    v %= 4096;                                  /* 单圈: 折回 0~4095 */
    if(v < 0) { v += 4096; }
    return v;
}

/* 前向声明: dxl_handle 里会调用(定义在文件后半部分) */
static void    dxl_apply_goals(uint16_t addr, uint16_t n);
static void    dxl_tx_begin(void);
static void    dxl_tx_segment(uint16_t addr, uint16_t len);
static void    dxl_tx_byte(uint32_t addr, uint8_t val);
static void    dxl_tx_abort(uint8_t err);
static uint8_t dxl_tx_end(void);

/* ---- P2: Status Return Level(68) 语义 ----
 *   0 = 除 PING 外一律不回
 *   1 = 只对 READ 回
 *   2 = 全部回(默认, 与 XL330 一致)
 * 广播 ID 本来就不回, 这条只作用于单播。 */
static uint8_t dxl_should_reply(uint8_t inst)
{
    uint8_t lvl = 2u;
    if(inst == DXL_INST_PING) { return 1u; }
    (void)dxl_table_get(DXL_ADDR_STATUS_RETURN_LEVEL, &lvl);
    if(lvl == 0u) { return 0u; }
    if(lvl == 1u) { return (uint8_t)(inst == DXL_INST_READ); }
    return 1u;
}

static void dxl_handle(uint8_t *f, uint16_t flen)
{
    uint8_t  id   = f[4];
    uint16_t len  = (uint16_t)(f[5] | ((uint16_t)f[6] << 8));
    uint8_t  inst = f[7];
    uint8_t  plen;
    uint8_t *param = &f[8];
    static uint8_t out[256];

    /* LEN 至少有 LEN(2)+INST(1)+CRC(2) = 5 */
    if(len < 3u) { return; }

    /* 诊断: 记录帧 */
    if(g_log_n < DXL_LOG_N) {
        g_log_id[g_log_n]   = id;
        g_log_inst[g_log_n] = inst;
        g_log_len[g_log_n]  = (uint8_t)(len > 255u ? 255u : len);
        g_log_n++;
    } else {
        g_log_extra++;
    }
    plen = (uint8_t)(len - 3u);                  /* LEN = 2(LEN字节) + 1(INST) + N */

    /* ID 过滤: 主 ID / 有效的 Secondary ID / 广播。
     * 主 ID 与 Secondary ID 相同时，按官方说明主 ID 优先。
     * Secondary ID 只有在 0~252 时才有效；253~255 表示关闭。 */
    s_req_secondary = 0u;
    s_suppress_status = 0u;
    {
        uint8_t sec_active = (uint8_t)((s_secondary_id <= 252u) ? 1u : 0u);
        uint8_t is_secondary = (uint8_t)((sec_active != 0u) &&
                                         (id == s_secondary_id) &&
                                         (id != s_id));
        if((id != s_id) && (is_secondary == 0u) && (id != DXL_BROADCAST_ID))
        {
            return;
        }
        if(is_secondary != 0u)
        {
            s_req_secondary = 1u;
            s_suppress_status = 1u;
        }
    }

    /* P3: 收到发给自己的有效指令 -> 喂看门狗。
     * 【不要在这里清 g_wd_tripped】手册规定 Bus Watchdog 超时后错误状态
     * 会保持(Bus Watchdog(98) 读作 -1), 只有写 Bus Watchdog(98)=0 才清除。
     * 原来这里顺手清标志, 导致超时后只要收到任何一帧, Goal 寄存器就
     * 重新变成可写, 与手册不符。 */
    s_wd_last_ms = DXL_WD_NOW_MS();

    switch(inst)
    {
        case DXL_INST_PING:
        #if DXL_ECHO_TEST
            /* 诊断: 原样回显请求帧(和回环测试一致) */
            {
                uint16_t q;
                uint8_t  sl;
                if(s_txq_cnt >= DXL_TXQ_N) {
                    s_txq_head = (uint8_t)((s_txq_head + 1u) % DXL_TXQ_N); s_txq_cnt--;
                }
                sl = (uint8_t)((s_txq_head + s_txq_cnt) % DXL_TXQ_N);
                for(q = 0; q < flen && q < DXL_TXQ_SLOT; q++) { s_txq[sl][q] = f[q]; }
                s_txq_len[sl] = (uint16_t)((flen < DXL_TXQ_SLOT) ? flen : DXL_TXQ_SLOT);
                s_txq_ts[sl]  = dxl_now_us();
                s_txq_due[sl] = g_tim2_ticks;
                s_txq_cnt++;
                s_tx_queued++;
            }
            break;
        #endif
        {
            /* PING 状态包参数 3 个(官方): Model LSB, Model MSB, 固件版本 */
            out[0] = (uint8_t)(DXL_MODEL_NUMBER & 0xFFu);
            out[1] = (uint8_t)(DXL_MODEL_NUMBER >> 8);
            out[2] = DXL_FW_VERSION;
            /* 广播 PING 也要回复 —— Dynamixel Wizard 的扫描就是靠这个:
             * 发 ID=0xFE 的 PING, 总线上每个设备用自己的 ID 应答。
             * 跳过广播的话 Wizard 就扫不到设备。 */
            {
                uint8_t rid = (id == DXL_BROADCAST_ID) ? s_id : id;
                dxl_send(rid, 0u, out, 3u);
                if((id == DXL_BROADCAST_ID) && (s_id != 0u))
                {
                    /* 广播 PING 由所有设备应答。按 ID 分配 3ms + 一个 PING
                     * 状态包时长的时隙，避免多机同时上总线；该预算与
                     * DynamixelSDK broadcastPing 的 3ms/ID 等待窗口一致。 */
                    uint32_t tx_us = (14u * 10u * 1000000u) / dxl_baud_now();
                    dxl_tx_delay_us((uint32_t)s_id * (3000u + tx_us));
                }
            }
            break;
        }
        case DXL_INST_READ:
        {
            uint16_t addr, n, k;
            uint8_t  ok = 1u;
            if(plen < 4u) { break; }
            addr = (uint16_t)(param[0] | ((uint16_t)param[1] << 8));
            n    = (uint16_t)(param[2] | ((uint16_t)param[3] << 8));
            if(n > sizeof(out)) { n = sizeof(out); }
            /* 未定义地址返回 0 而不是报错 —— Wizard 会一次性读一大块控制表,
             * 中间只要有一个地址未定义就报 DATA_RANGE 的话, 它会认为设备异常。 */
            for(k = 0; k < n; k++)
            {
                dxl_table_get((uint16_t)(addr + k), &out[k]);
            }
            /* 注意: READ 的应答里 ERR 字段用 DATA_RANGE 表示地址非法 */
            if(id != DXL_BROADCAST_ID && dxl_should_reply(inst))
            {
                dxl_send(id, (uint8_t)(ok ? 0u : DXL_ERR_DATA_RANGE), out, (uint8_t)n);
            }
            break;
        }
        case DXL_INST_WRITE:
        {
            uint16_t addr, k, n;
            uint8_t  err;

            /* LEN = 1(INST) + 2(ADDR) + N(DATA) + 2(CRC) -> plen = 2 + N */
            if(plen < 3u)                    /* 至少 2 字节地址 + 1 字节数据 */
            {
                if(id != DXL_BROADCAST_ID) { dxl_send(id, DXL_ERR_DATA_LENGTH, 0, 0u); }
                break;
            }
            addr = (uint16_t)(param[0] | ((uint16_t)param[1] << 8));
            n    = (uint16_t)(plen - 2u);

            dxl_tx_begin();
            dxl_tx_segment(addr, n);
            for(k = 0; k < n; k++)
            {
                dxl_tx_byte((uint32_t)addr + k, param[2 + k]);
            }
            /* 先验证整帧，全部通过后才统一提交；任一半途错误不会留下覆盖值。
             * 多字节寄存器与 Indirect Data 的目标值在 dxl_tx_end() 中统一应用。 */
            err = dxl_tx_end();
            if(id != DXL_BROADCAST_ID && dxl_should_reply(inst))
            {
                dxl_send(id, err, 0, 0u);
            }
            break;
        }
        /* -------------------- Sync Write (0x83) --------------------
         * 参数: ADDR_L ADDR_H  LEN_L LEN_H  [ID1 DATA(LEN)] [ID2 DATA(LEN)] ...
         * 一帧给多个设备写同一段寄存器 —— 多舵机系统的标准做法。
         * 广播指令, 不回状态包。 */
        case DXL_INST_SYNC_WRITE:
        {
            uint16_t addr, len, p, k;

            if(plen < 4u) { break; }
            addr = (uint16_t)(param[0] | ((uint16_t)param[1] << 8));
            len  = (uint16_t)(param[2] | ((uint16_t)param[3] << 8));
            if(len == 0u || len > 32u) { break; }

            dxl_tx_begin();
            p = 4u;
            while((uint16_t)(p + 1u + len) <= plen)
            {
                uint8_t did = param[p];
                /* 只处理自己; 广播 ID 也接受 */
                if((did == s_id) || (did == DXL_BROADCAST_ID))
                {
                    dxl_tx_segment(addr, len);
                    for(k = 0; k < len; k++)
                    {
                        dxl_tx_byte((uint32_t)addr + k, param[p + 1u + k]);
                    }
                }
                p = (uint16_t)(p + 1u + len);
            }
            if(p != plen) { dxl_tx_abort(DXL_ERR_DATA_LENGTH); }
            (void)dxl_tx_end();   /* 广播指令, 不回包 */
            s_unknown += 0u;
            break;
        }
        /* -------------------- Bulk Write (0x93) --------------------
         * 参数: [ID1 ADDR_L ADDR_H LEN_L LEN_H DATA(LEN1)] [ID2 ...] ...
         * 每个设备可以写不同的地址和长度。广播指令, 不回状态包。 */
        case DXL_INST_BULK_WRITE:
        {
            uint16_t p = 0u;

            dxl_tx_begin();
            while((uint16_t)(p + 5u) <= plen)
            {
                uint8_t  did  = param[p];
                uint16_t addr = (uint16_t)(param[p+1] | ((uint16_t)param[p+2] << 8));
                uint16_t len  = (uint16_t)(param[p+3] | ((uint16_t)param[p+4] << 8));
                uint16_t k;

                if(len == 0u || len > 32u)
                {
                    dxl_tx_abort(DXL_ERR_DATA_LENGTH);
                    break;
                }
                if((uint16_t)(p + 5u + len) > plen)
                {
                    dxl_tx_abort(DXL_ERR_DATA_LENGTH);
                    break;
                }

                if((did == s_id) || (did == DXL_BROADCAST_ID))
                {
                    dxl_tx_segment(addr, len);
                    for(k = 0; k < len; k++)
                    {
                        dxl_tx_byte((uint32_t)addr + k, param[p + 5u + k]);
                    }
                }
                p = (uint16_t)(p + 5u + len);
            }
            if(p != plen) { dxl_tx_abort(DXL_ERR_DATA_LENGTH); }
            (void)dxl_tx_end();   /* 广播指令, 不回包 */
            break;
        }
        /* -------------------- Sync Read (0x82) --------------------
         * 参数: ADDR_L ADDR_H  LEN_L LEN_H  ID1 ID2 ID3 ...
         * 手册: "Status Packet will be returned in order, according to
         *        input ID in the Instruction Packet."
         * 主机端(dynamixel_sdk)只发不收, 之后按 ID 顺序挨个 readRx,
         * 且超时 = 单包时长 x N + 32ms(LATENCY_TIMER*2), 几乎没有时序压力。
         * 所以每个设备必须自己算出"我在列表里排第几", 按索引错开回包。 */
        case DXL_INST_SYNC_READ:
        {
            uint16_t addr, len, k, idx, cnt;

            if(plen < 5u) { break; }
            addr = (uint16_t)(param[0] | ((uint16_t)param[1] << 8));
            len  = (uint16_t)(param[2] | ((uint16_t)param[3] << 8));
            if(len == 0u || len > sizeof(out)) { break; }

            cnt = (uint16_t)(plen - 4u);          /* ID 个数 */
            for(idx = 0; idx < cnt; idx++)
            {
                if(param[4u + idx] != s_id) { continue; }

                if(dxl_should_reply(DXL_INST_READ))
                {
                    for(k = 0; k < len; k++)
                    {
                        (void)dxl_table_get((uint16_t)(addr + k), &out[k]);
                    }
                    dxl_send(s_id, 0u, out, (uint8_t)len);

                    /* 按列表索引错开: 第 idx 个 ID 在 Return Delay 后
                     * 再等 idx * 单包传输时长 * 1.5；不能直接改 s_txq_ts，
                     * 否则未来时间戳会让 RDT 判定立即通过。 */
                    if(idx > 0u)
                    {
                        dxl_tx_delay_us(dxl_sync_delay_us(len, idx));
                    }
                }
                break;                             /* 只处理一次 */
            }
            break;
        }

        /* -------------------- Bulk Read (0x92) --------------------
         * 参数: [ID1 ADDR1(2) LEN1(2)] [ID2 ADDR2(2) LEN2(2)] ...
         * 每个设备可以读不同地址/长度; 同样按索引错开回包。 */
        case DXL_INST_BULK_READ:
        {
            uint16_t p = 0u, idx = 0u;

            while((uint16_t)(p + 5u) <= plen)
            {
                uint8_t  did  = param[p];
                uint16_t addr = (uint16_t)(param[p+1] | ((uint16_t)param[p+2] << 8));
                uint16_t len  = (uint16_t)(param[p+3] | ((uint16_t)param[p+4] << 8));

                if(len == 0u || len > sizeof(out)) { break; }
                if((uint16_t)(p + 5u) > plen)     { break; }

                if(did == s_id)
                {
                    uint16_t k;
                    if(dxl_should_reply(DXL_INST_READ))
                    {
                        for(k = 0; k < len; k++)
                        {
                            (void)dxl_table_get((uint16_t)(addr + k), &out[k]);
                        }
                        dxl_send(s_id, 0u, out, (uint8_t)len);
                        if(idx > 0u)
                        {
                            dxl_tx_delay_us(dxl_sync_delay_us(len, idx));
                        }
                    }
                    break;
                }
                /* Bulk Read 每项只有 5 字节头，没有 data；这里误加 len
                 * 会跳过后续 ID，导致多机 Bulk Read 只有第一台应答。 */
                p = (uint16_t)(p + 5u);
                idx++;
            }
            break;
        }

        /* Reg Write (0x04): 登记一条 WRITE, 暂不执行 */
        case DXL_INST_REG_WRITE:
        {
            uint16_t addr, k, n;
            if(plen < 3u) { break; }
            addr = (uint16_t)(param[0] | ((uint16_t)param[1] << 8));
            n    = (uint16_t)(plen - 2u);
            if(n > sizeof(s_reg_data)) { n = sizeof(s_reg_data); }
            for(k = 0; k < n; k++) { s_reg_data[k] = param[2 + k]; }
            s_reg_addr  = addr;
            s_reg_len   = n;
            s_reg_valid = 1u;
            if(id != DXL_BROADCAST_ID) { dxl_send(id, 0u, 0, 0u); }
            break;
        }

        /* Action (0x05): 执行之前登记的指令。
         * 常用手法: 多个舵机各自 Reg Write 登记目标, 主机再发一条
         * 【广播 ACTION】, 所有舵机同时开始动 —— 真正的同步启动。 */
        case DXL_INST_ACTION:
        {
            uint8_t err = 0u;
            if(s_reg_valid)
            {
                uint16_t k;
                dxl_tx_begin();
                dxl_tx_segment(s_reg_addr, s_reg_len);
                for(k = 0; k < s_reg_len; k++)
                {
                    dxl_tx_byte((uint32_t)s_reg_addr + k, s_reg_data[k]);
                }
                err = dxl_tx_end();
                s_reg_valid = 0u;
            }
            if(id != DXL_BROADCAST_ID) { dxl_send(id, err, 0, 0u); }
            break;
        }

        /* Control Table Backup (0x20): P1=1 备份，P1=2 恢复 EEPROM。
         * 官方要求 Torque=0；固定参数高 4 字节 "CTRL" (43 54 52 4C)。 */
        case DXL_INST_CONTROL_TABLE_BACKUP:
        {
            uint8_t err = 0u;
            if(plen != 5u || param[0] == 0u ||
               param[1] != 0x43u || param[2] != 0x54u ||
               param[3] != 0x52u || param[4] != 0x4Cu)
            {
                err = (plen != 5u) ? DXL_ERR_DATA_LENGTH : DXL_ERR_DATA_RANGE;
            }
            else if(param[0] != 0x01u && param[0] != 0x02u)
            {
                err = DXL_ERR_DATA_RANGE;
            }
            else if((param[0] == 0x02u) && (s_req_secondary != 0u))
            {
                /* 官方 Secondary ID 不能修改 EEPROM；Restore EEPROM 立即拒绝。 */
                err = DXL_ERR_ACCESS;
            }
            else if(ctrl_enabled() != 0u || s_cfg_saving != 0u)
            {
                err = DXL_ERR_RESULT_FAIL;
            }
            else if(param[0] == 0x01u)
            {
                if(dxl_backup_write_current() == 0u) { err = DXL_ERR_RESULT_FAIL; }
            }
            else
            {
                if(dxl_backup_restore_eeprom() == 0u) { err = DXL_ERR_RESULT_FAIL; }
            }
            if(id != DXL_BROADCAST_ID) { dxl_send(id, err, 0, 0u); }
            break;
        }
        /* MG996Pro 出厂校准扩展指令(0x60)。不使用控制表寄存器。
         *   0x01 GET  : 读回校准状态和电流零点
         *   0x02 RUN  : [0x02, flags] 采电流零点并保存；flags bit0=编码器反向
         *   0x03 CLEAR: 清除校准记录
         * RUN/CLEAR 成功后自动 REBOOT，使新方向在启动时干净生效。 */
        case DXL_INST_MG_FACTORY_CAL:
        {
            uint8_t err = 0u;
            uint8_t sub;
            uint8_t data[6];
            uint8_t data_len = 0u;

            if(plen < 1u)
            {
                if(id != DXL_BROADCAST_ID)
                {
                    dxl_send(id, DXL_ERR_DATA_LENGTH, 0u, 0u);
                }
                break;
            }
            sub = param[0];

            if(sub == DXL_MGCAL_GET)
            {
                if(id == DXL_BROADCAST_ID) { break; }
                if(plen != 1u)
                {
                    dxl_send(id, DXL_ERR_DATA_LENGTH, 0u, 0u);
                    break;
                }
                data[0] = (uint8_t)((mg_cal_valid() ? 1u : 0u) |
                                    (mg_cal_invert() ? 2u : 0u));
                data[1] = 0u;
                {
                    uint16_t z = mg_cal_cur_zero_q4();
                    uint16_t m = mg_cal_cur_zero_mag_q4();
                    data[2] = (uint8_t)(z & 0xFFu);
                    data[3] = (uint8_t)(z >> 8);
                    data[4] = (uint8_t)(m & 0xFFu);
                    data[5] = (uint8_t)(m >> 8);
                }
                dxl_send(id, 0u, data, 6u);
                break;
            }

            if(sub == DXL_MGCAL_RUN)
            {
                if(plen != 2u) { err = DXL_ERR_DATA_LENGTH; }
                else if((param[1] & (uint8_t)~DXL_MGCAL_FLAG_INVERT) != 0u)
                {
                    err = DXL_ERR_DATA_RANGE;
                }
            }
            else if(sub == DXL_MGCAL_CLEAR)
            {
                if(plen != 1u) { err = DXL_ERR_DATA_LENGTH; }
            }
            else
            {
                if(id != DXL_BROADCAST_ID)
                {
                    dxl_send(id, DXL_ERR_DATA_RANGE, 0u, 0u);
                }
                break;
            }

            /* 校准和清除都会写 Flash，禁止广播/Secondary，且必须
             * Torque=0、没有待落盘配置或重启请求。 */
            if(id == DXL_BROADCAST_ID) { break; }
            if(err == 0u && s_req_secondary != 0u) { err = DXL_ERR_ACCESS; }
            if(err == 0u && ctrl_enabled() != 0u)  { err = DXL_ERR_ACCESS; }
            if(err == 0u && (s_cfg_saving != 0u || s_cfg_dirty != 0u ||
                             s_reboot_req != 0u || s_ota_reboot_req != 0u ||
                             s_restore_eeprom_reboot_req != 0u ||
                             s_factory_reset_req != 0u))
            {
                err = DXL_ERR_RESULT_FAIL;
            }

            if(err == 0u)
            {
                /* 明确关输出，防止硬件仍处于上一次驱动的残留状态。 */
                ctrl_set_enable(0u);
                s_cfg_torque_pending = 0u;

                if(sub == DXL_MGCAL_CLEAR)
                {
                    if(mg_cal_clear() == 0u) { err = DXL_ERR_RESULT_FAIL; }
                }
                else
                {
                    uint16_t t0;
                    uint16_t z = 0u, m = 0u;
                    uint8_t  ok = 0u;

                    /* Torque 关闭后等一小段让电流通路稳定，再开始
                     * 两阶段采样（原始 ADC 中点 + 零电流整流底噪）。 */
                    t0 = DXL_WD_NOW_MS();
                    while((uint16_t)(DXL_WD_NOW_MS() - t0) < 10u) { }
                    sens_cur_cal_abort();
                    sens_cur_cal_start();
                    t0 = DXL_WD_NOW_MS();
                    while(sens_cur_cal_done() == 0u)
                    {
                        if((uint16_t)(DXL_WD_NOW_MS() - t0) > 100u) { break; }
                    }
                    if(sens_cur_cal_done() != 0u)
                    {
                        ok = sens_cur_cal_get(&z, &m);
                    }
                    sens_cur_cal_abort();

                    /* 1ADC码≈1.6mA。零点应在1.65V附近；零电流底噪
                     * 超过约100mA说明电机不在零电流状态，拒绝保存。 */
                    if(ok == 0u ||
                       z < (1536u * 16u) || z > (2560u * 16u) ||
                       m > (64u * 16u))
                    {
                        err = DXL_ERR_RESULT_FAIL;
                    }
                    else if(mg_cal_save((param[1] & DXL_MGCAL_FLAG_INVERT)
                                        ? 1u : 0u, z, m) == 0u)
                    {
                        err = DXL_ERR_RESULT_FAIL;
                    }
                    else
                    {
                        data[0] = (uint8_t)(1u |
                                   ((param[1] & DXL_MGCAL_FLAG_INVERT)
                                    ? 2u : 0u));
                        data[1] = 0u;
                        data[2] = (uint8_t)(z & 0xFFu);
                        data[3] = (uint8_t)(z >> 8);
                        data[4] = (uint8_t)(m & 0xFFu);
                        data[5] = (uint8_t)(m >> 8);
                        data_len = 6u;
                    }
                }
            }

            if(id != DXL_BROADCAST_ID)
            {
                dxl_send(id, err,
                         (err == 0u && data_len != 0u) ? data : NULL,
                         (err == 0u) ? data_len : 0u);
            }
            if(err == 0u) { s_reboot_req = 1u; }
            break;
        }
        /* FACTORY_RESET (0x06): 恢复本工程出厂默认并自动重启。
         * 官方参数:
         *   0xFF = 复位所有; 0x01 = 除 ID 外全部复位;
         *   0x02 = 除 ID 和 Baud Rate 外全部复位。
         * 官方安全限制: 广播 ID + 0xFF 不执行。
         * 重启后由备份寄存器标记驱动 4 次 LED 闪烁。 */
        case DXL_INST_FACTORY_RESET:
        {
            uint16_t a;
            uint8_t  opt;
            uint8_t  saved_id = s_id;
            uint8_t  saved_baud = s_baud;

            if(plen < 1u)
            {
                if(id != DXL_BROADCAST_ID) { dxl_send(id, DXL_ERR_DATA_LENGTH, 0, 0u); }
                break;
            }
            opt = param[0];
            if(opt != 0xFFu && opt != 0x01u && opt != 0x02u)
            {
                if(id != DXL_BROADCAST_ID) { dxl_send(id, DXL_ERR_DATA_LIMIT, 0, 0u); }
                break;
            }
            if((id == DXL_BROADCAST_ID) && (opt == 0xFFu))
            {
                break;                       /* 官方: 广播 + Reset All 不执行 */
            }

            for(a = 0; a < 64u; a++)
            {
                if(ct_attr[a] & 1u)
                {
                    s_ct_ovr[a] = 0u;
                    ct_clr((uint16_t)a);      /* 清覆盖标记 -> 回到固件默认值 */
                }
            }
            dxl_indirect_defaults();          /* RAM 区 Indirect Address/Data 也回默认 */
            if(opt == 0xFFu)
            {
                s_id   = 1u;                     /* 固件默认 ID */
                s_baud = 6u;                     /* 工程默认 4 Mbps */
            }
            else if(opt == 0x01u)
            {
                s_id   = saved_id;               /* 保留 ID */
                s_baud = 6u;                     /* 其余复位, 包括 Baud */
                s_ct_ovr[7] = saved_id;          /* 让 ID 读回和落盘都保持原值 */
                ct_mark(7u);
            }
            else
            {
                s_id   = saved_id;               /* 保留 ID */
                s_baud = saved_baud;             /* 保留 Baud */
                s_ct_ovr[7] = saved_id;
                ct_mark(7u);
                s_ct_ovr[8] = saved_baud;
                ct_mark(8u);
            }
            s_rdt_us      = 500u;                /* 250 x 2us */
            s_rdt_next    = 500u;
            s_rdt_pending = 0u;
            s_baud_pending = 0u;
            s_op_mode     = 3u;
            s_drive_mode  = 0u;
            g_drive_dir   = 0u;
            g_dxl_ext_pos = 0u;
            ctrl_set_enable(0u);
            s_cfg_torque_pending = 0u;
            ctrl_set_mode(CTRL_MODE_POSITION);
            ctrl_pos_set_multiturn(0u);
            ctrl_pos_set_ref(ctrl_pos_fb());
            dxl_reset_goal_limits();             /* Goal Current/PWM 回到 Limit */
            s_cfg_dirty = 1u;                    /* 新的默认值落盘后再自动重启 */
            s_cfg_dirty_ms = DXL_WD_NOW_MS();
            s_cfg_retry = 0u;
            s_factory_reset_req = 1u;
            if(id != DXL_BROADCAST_ID) { dxl_send(id, 0u, 0, 0u); }
            break;
        }

        /* REBOOT (0x08): 清掉 Shutdown 锁存, 让电机可以重新使能。
        /* REBOOT (0x08): 【真正重启 MCU】
         * 手册: REBOOT 会重启舵机 —— RAM 里的设置(Torque Enable/Goal 等)
         * 清回默认, EEPROM 重新读取, 错误位清除。不是"只清错误"。
         * 先回应答, 实际复位在 dxl_cfg_poll() 里等 TX 队列排空后执行,
         * 保证状态包完整发出。 */
        case DXL_INST_REBOOT:
            ctrl_clear_fault();
            s_cfg_torque_pending = 0u;
            if(id != DXL_BROADCAST_ID) { dxl_send(id, 0u, 0, 0u); }
            s_reboot_req = 1u;
            break;

          default:
              s_unknown++;
              if(id != DXL_BROADCAST_ID)
              {
                  dxl_send(id, DXL_ERR_ACCESS, 0, 0u);
              }
              break;
      }
      s_suppress_status = 0u;
      s_req_secondary = 0u;
  }

/* ---------------- 接收状态机 ---------------- */
void dxl_rx_byte(uint8_t c)
{
    g_raw_total++;
    /* 环形缓冲: 保留最近 DXL_RAW_N 个字节(不过滤, 保证帧结构完整) */
    g_raw_buf[g_raw_pos] = c;
    g_raw_pos = (uint16_t)((g_raw_pos + 1u) % DXL_RAW_N);
    if(g_raw_n < DXL_RAW_N) { g_raw_n++; }
    s_rxbytes++;
    /* 帧头: FF FF FD 00 */
    if(s_hdr < 4u)
    {
        static const uint8_t hdr[4] = { 0xFFu, 0xFFu, 0xFDu, 0x00u };
        if(c == hdr[s_hdr]) { s_hdr++; }
        else                { s_hdr = (c == 0xFFu) ? 1u : 0u; }
        return;
    }

    if(s_rxlen >= DXL_RXBUF_MAX) { s_hdr = 0u; s_rxlen = 0u; return; }
    s_rx[s_rxlen++] = c;

    /* 帧头之后至少需要: ID(1) LEN(2) INST(1) CRC(2) = 6 字节 */
    if(s_rxlen >= 6u)
    {
        uint16_t len = (uint16_t)(s_rx[1] | ((uint16_t)s_rx[2] << 8));
        uint16_t total;
        /* LEN 定义(Dynamixel 2.0): 从 LEN 字段本身算起, 到最后一个参数为止,
         * 即 LEN = 2(LEN字节) + 1(INST) + N(PARAM), 不含 ID 和 CRC。
         *   PING 帧: FF FF FD 00 | 01 | 03 00 | 01 | CRC  -> LEN=3
         * s_rx 从帧头之后开始, 所以总字节数 = 1(ID) + LEN + 2(CRC) = LEN + 3 */
        if(len < 3u || len > (DXL_RXBUF_MAX - 3u)) { s_hdr = 0u; s_rxlen = 0u; return; }
        total = (uint16_t)(3u + len);
        if(s_rxlen >= total)
        {
            uint16_t crc_rx = (uint16_t)(s_rx[total - 2u] | ((uint16_t)s_rx[total - 1u] << 8));
            /* 先算帧头 FF FF FD 00, 再接 s_rx(ID..最后一个参数) */
            uint16_t crc_c  = dxl_crc16_seed(dxl_crc16(dxl_hdr, 4u), s_rx, (uint16_t)(total - 2u));
#if DXL_SKIP_CRC
            if(1)   /* 诊断: 暂时不校验 CRC */
#else
            if(crc_rx == crc_c)
#endif
            {
                s_frames++;
#if DXL_DEBUG
                {
                    uint16_t q;
                    printf("[DXL RX %u] FF FF FD 00 ", (unsigned)s_frames);
                    for(q = 0; q < total; q++) { printf("%02X ", s_rx[q]); }
                    printf("\r\n");
                }
#endif
                /* 组装成含帧头的完整帧给 dxl_handle 用 */
                {
                    /* 不在这里(ISR里)处理 —— 只把整帧存起来置标志,
                     * 由主循环的 dxl_poll() 调 dxl_handle()。
                     * 这和回环测试的结构一致(ISR 只累积+置标志,
                     * 校验和应答都在主循环做)。 */
                    uint8_t k;
                    uint8_t slot;
                    if(s_rxq_cnt >= DXL_RXQ_N)      /* 队列满则丢最老的 */
                    {
                        s_rxq_head = (uint8_t)((s_rxq_head + 1u) % DXL_RXQ_N);
                        s_rxq_cnt--;
                    }
                    slot = (uint8_t)((s_rxq_head + s_rxq_cnt) % DXL_RXQ_N);
                    s_rxq[slot][0] = 0xFFu; s_rxq[slot][1] = 0xFFu;
                    s_rxq[slot][2] = 0xFDu; s_rxq[slot][3] = 0x00u;
                    for(k = 0; k < (uint8_t)total; k++) { s_rxq[slot][4u + k] = s_rx[k]; }
                    s_rxq_len[slot] = (uint16_t)(total + 4u);
                    s_rxq_cnt++;
                }
            }
            else
            {
                s_badcrc++;
#if DXL_DEBUG
                printf("[DXL CRC bad] got=%04X calc=%04X\r\n", crc_rx, crc_c);
#endif
            }
            s_hdr = 0u; s_rxlen = 0u;
        }
    }
}

/* 波特率索引 -> 实际波特率(Protocol 2.0 定义) */
static uint32_t dxl_baud_from_index(uint8_t idx)
{
    switch(idx)
    {
        case 0u: return 9600u;
        case 1u: return 57600u;
        case 2u: return 115200u;
        case 3u: return 1000000u;
        case 4u: return 2000000u;
        case 5u: return 3000000u;
        case 6u: return 4000000u;
        default: return 0u;
    }
}

/* 从控制表拼一个多字节小端值(带符号扩展) */
static int32_t ct_read_le(uint16_t addr, uint8_t n)
{
    int32_t v = 0;
    uint8_t k, b;
    for(k = 0; k < n; k++)
    {
        b = 0u;
        (void)dxl_table_get((uint16_t)(addr + k), &b);
        v |= ((int32_t)b) << (8u * (uint32_t)k);
    }

    if(n < 4u)
    {
        int32_t sign = (int32_t)1 << (8u * (uint32_t)n - 1u);
        if(v & sign) { v -= (sign << 1); }
    }
    return v;
}

/* 应用速度模式的 Goal Velocity，并按 Velocity Limit(44) 做有效值钳位。
 *
 * XL330 e-Manual:
 *   Goal Velocity(104) Range = -Velocity Limit(44) ~ Velocity Limit(44)
 *   "Goal Velocity(104) can not exceed Velocity Limit(44)."
 *   https://docs.robotis.com/docs/dxl/model_reference/x_series/xl_series/xl330-m288/
 * 因此这里按当前 Velocity Limit 对有效给定做钳位；读取 Goal Velocity 时
 * 仍保留主机写入的原始值(与 Goal PWM/Goal Current 的现有实现一致)。
 * 单位：Goal Velocity 和 Velocity Limit 都是 0.229 rpm/单位。 */
static void dxl_apply_goal_velocity(void)
{
    int32_t v   = ct_read_le(104u, 4u);
    int32_t lim = ct_read_le(44u, 4u);

    if(lim < 0)    { lim = 0; }
    if(lim > 2047) { lim = 2047; }
    if(v >  lim) { v =  lim; }
    if(v < -lim) { v = -lim; }
    ctrl_vel_set_ref((float)v * 0.229f);
}

/* PWM Limit(36) / Current Limit(38) 的有效上限（含硬件满量程兜底）。 */
static int32_t dxl_pwm_limit_code(void)
{
    int32_t v = ct_read_le(36u, 2u);
    if(v < 0)   { v = 0; }
    if(v > 885) { v = 885; }
    return v;
}

static int32_t dxl_current_limit_code(void)
{
    int32_t v = ct_read_le(38u, 2u);
    if(v < 0)    { v = 0; }
    if(v > 2500) { v = 2500; }
    return v;
}

/* 取当前生效 Goal 值，并限制到对应 Limit 内。
 * 严格写入校验会阻止新写超过 Limit 的 Goal；这里仍保留钳位，
 * 用于处理“先写 Goal、后降低 Limit”时既有 Goal 需要立即收窄的场景。 */
static int32_t dxl_goal_pwm_effective(void)
{
    int32_t v   = (int16_t)ct_read_le(100u, 2u);
    int32_t lim = dxl_pwm_limit_code();
    if(v >  lim) { v =  lim; }
    if(v < -lim) { v = -lim; }
    return v;
}

static int32_t dxl_goal_current_effective(void)
{
    int32_t v   = (int16_t)ct_read_le(102u, 2u);
    int32_t lim = dxl_current_limit_code();
    if(v >  lim) { v =  lim; }
    if(v < -lim) { v = -lim; }
    return v;
}

static void dxl_apply_goal_pwm_effective(void)
{
    int32_t v   = dxl_goal_pwm_effective();
    int32_t mag = (v < 0) ? -v : v;

    ctrl_set_limit((uint16_t)((mag * 1000) / 885));
    ctrl_set_duty((int16_t)((v * 1000) / 885));
}

static void dxl_apply_goal_current_effective(void)
{
    int32_t v   = dxl_goal_current_effective();
    int32_t mag = (v < 0) ? -v : v;

    if(s_op_mode == 0u)      { ctrl_set_ref_ma((int16_t)v); }
    else if(s_op_mode == 5u) { ctrl_vel_set_imax((uint16_t)mag); }
}

/* 1 字节控制表值按无符号读取。ct_read_le() 对不足 4 字节会做符号扩展，
 * 149~155 的自定义 RAM 参数范围为 0~255，不能把 >=128 变成负数。 */
static uint8_t dxl_ct_u8(uint16_t addr)
{
    return (uint8_t)(ct_read_le(addr, 1u) & 0xFF);
}

static uint16_t dxl_ct_u16(uint16_t addr)
{
    return (uint16_t)(ct_read_le(addr, 2u) & 0xFFFF);
}

/* 写回 16 位覆盖值：控制层夹紧后，让 DXL 读回与真实生效值一致。 */
static void dxl_ct_store_u16(uint16_t addr, uint16_t val)
{
    s_ct_ovr[addr]      = (uint8_t)(val & 0xFFu);
    s_ct_ovr[addr + 1u] = (uint8_t)(val >> 8);
    ct_mark(addr);
    ct_mark((uint16_t)(addr + 1u));
}

/* Drive Mode(10) bit3 = Torque On by Goal Update.
 *
 * XL330 e-Manual:
 *   [0] Performing a given command only if Torque Enable(64) is '1'
 *   [1] Performing a given command regardless of Torque Enable(64). If the
 *       value is '0' and the command is given, Torque Enable(64) switches
 *       to '1' and performs the command.
 *
 * 手册把 Goal PWM(100)、Goal Current(102)、Goal Velocity(104)、
 * Goal Position(116) 统称为 Goal Value，没有把 bit3 限定为 Goal Position，
 * 也没有限定只对"当前模式的 Goal"生效。因此任一 Goal Value 写成功都算一次
 * Goal Update；是否自动使能则统一在本事务的 Goal 应用完成后决定。
 *
 * 这个判断同时覆盖 Indirect Data 写转发（apply_goals 会以目标地址调用），
 * 以及 WRITE / SYNC_WRITE / BULK_WRITE / REG_WRITE+ACTION 的事务提交路径。
 * 如果正在写 Flash 配置，自动使能沿用原有延后逻辑，避免在擦写期间上扭矩。
 */
static uint8_t dxl_goal_value_written(uint16_t addr, uint16_t end)
{
    return (uint8_t)(
        (addr < 102u && end > 100u) ||   /* Goal PWM(100, 2B)     */
        (addr < 104u && end > 102u) ||   /* Goal Current(102, 2B) */
        (addr < 108u && end > 104u) ||   /* Goal Velocity(104, 4B)*/
        (addr < 120u && end > 116u));    /* Goal Position(116, 4B)*/
}

static void dxl_goal_torque_update(uint16_t addr, uint16_t end)
{
    if((s_drive_mode & 0x08u) == 0u) { return; }
    if(dxl_goal_value_written(addr, end) == 0u) { return; }
    if(ctrl_enabled()) { return; }

    if(s_cfg_saving != 0u) { s_cfg_torque_pending |= 1u; }
    else                    { ctrl_set_enable(1u); }
}

/* 一次 WRITE 处理完之后, 把"动作类"多字节寄存器应用到控制环。 */
static void dxl_apply_goals(uint16_t addr, uint16_t n)
{
    uint16_t end = (uint16_t)(addr + n);      /* 写入区间 [addr, end) */

    /* 148~155 是 RAM 自定义参数；所有字节写完后按新值统一下发。 */
    if(addr <= 155u && end > 148u)
    {
        if(addr <= 148u && end > 148u) { ctrl_pos_set_db_enabled(dxl_ct_u8(148u)); }
        if(addr <= 149u && end > 149u) { ctrl_pos_set_db(dxl_ct_u8(149u)); }
        if(addr <= 150u && end > 150u) { ctrl_pos_set_hold((int16_t)dxl_ct_u8(150u)); }
        if(addr <= 151u && end > 151u) { ctrl_pos_set_igate((int16_t)dxl_ct_u8(151u)); }
        if(addr <= 152u && end > 152u) { ctrl_pos_set_ighyst((int16_t)dxl_ct_u8(152u)); }
        if(addr <= 153u && end > 153u) { ctrl_pos_set_ilim((float)dxl_ct_u8(153u) * 0.01f); }
        if(addr <= 154u && end > 154u) { ctrl_vel_set_ilim((float)dxl_ct_u8(154u) * 0.01f); }
        if(addr <= 155u && end > 155u) { ctrl_cur_set_ilim((float)dxl_ct_u8(155u) * 0.01f); }
    }

    /* 156~161: 电流环 Kp / Ki / 反馈低通 α（16 位小端，RAM）。
     * Kp 与 Ki 一起下发，避免只改其中一个时读到另一个的中间/旧值；
     * 夹紧后回写覆盖层，保证 DXL 读回等于控制层实际值。 */
    if(addr <= 159u && end > 156u)
    {
        uint16_t kp = dxl_ct_u16(DXL_CUR_KP_ADDR);
        uint16_t ki = dxl_ct_u16(DXL_CUR_KI_ADDR);
        if(kp > DXL_CUR_KP_MAX) { kp = DXL_CUR_KP_MAX; }
        if(ki > DXL_CUR_KI_MAX) { ki = DXL_CUR_KI_MAX; }
        dxl_ct_store_u16(DXL_CUR_KP_ADDR, kp);
        dxl_ct_store_u16(DXL_CUR_KI_ADDR, ki);
        ctrl_set_gains((float)kp / 1000.0f, (float)ki / 10.0f);
    }
    if(addr <= 161u && end > 160u)
    {
        uint16_t lp = dxl_ct_u16(DXL_CUR_LPF_ADDR);
        if(lp < DXL_CUR_LPF_MIN) { lp = DXL_CUR_LPF_MIN; }
        if(lp > DXL_CUR_LPF_MAX) { lp = DXL_CUR_LPF_MAX; }
        dxl_ct_store_u16(DXL_CUR_LPF_ADDR, lp);
        ctrl_set_lpf((float)lp / 10000.0f);
    }

    /* Goal PWM (100, 2 字节, i16): 当前 PWM 输出上限。
     * 有效值受 PWM Limit(36) 限制，同时以 885=100% 换算到内部 permil。
     * Limit 降低时即使 Goal 寄存器保留原值，也必须按新 Limits 生效。 */
    if(addr <= 100u && end >= 102u)
    {
        dxl_apply_goal_pwm_effective();
    }

    /* Goal Current (102, 2 字节, i16): 当前电流给定/限幅。
     * 语义按模式区分(与 XL330 一致):
     *   模式 0 (Current Control)      -> 直接就是电流给定
     *   其他模式(位置/速度/PWM)        -> 速度环的输出电流限幅 s_vimax
     * 切换模式时由 Current Limit(38) 复位；有效值不得超过 Current Limit。 */
    if(addr <= 102u && end >= 104u)
    {
        dxl_apply_goal_current_effective();
    }

    /* Goal Velocity (104, 4 字节, i32): 0.229 rpm/单位 */
    if(addr <= 104u && end >= 108u)
    {
        dxl_apply_goal_velocity();
    }

    /* Velocity Limit(44) 改动后立即重新钳位已写入的 Goal Velocity。
     * 否则速度模式的当前给定会继续使用旧限值，直到主机重新写 Goal Velocity。 */
    if(addr <= 47u && end > 44u)
    {
        dxl_apply_goal_velocity();
    }

    /* Goal Position (116, 4 字节, i32): 4096 = 360 deg
     * 注意: 条件放宽成"只要写到 116~119 范围内就应用"。主机(尤其 Wizard)
     * 有可能把 4 字节拆成两次写, 严格要求覆盖全部 4 字节会导致漏应用 ——
     * 表现就是"点了目标偶尔不生效, 指针跳过去又弹回原值"。 */
      /* Current Limit(38, 2B) / Temperature Limit(31, 1B):
       * 目标、限值都是 EEPROM 区寄存器, 写入要求 Torque=0, 这里写完就应用。
       * 范围(用户定): 电流 0~2500mA, 温度 0~100C。0 = 关闭该项保护。 */
      /* ---- Profile Velocity(112) / Profile Acceleration(108) ----
       * 单位换算:
       *   Profile Velocity      : 0.229 rev/min  -> rpm = raw * 0.229
       *   Profile Acceleration : 214.577 rev/min^2 -> rpm/s
       *                          手册定义 1 [rev/min^2] = 214.577
       *                          -> rpm/s = raw * 214.577 / 60
       * Profile Velocity = 0 表示不使用轨迹(直接跳变), 与真机一致。 */
      if((addr <= 111u && end > 108u) || (addr <= 115u && end > 112u))
      {
          float pv = (float)ct_read_le(112u, 4u) * 0.229f;          /* rpm */
          float pa = (float)ct_read_le(108u, 4u) * 214.577f / 60.0f; /* rpm/s */
          if(pv < 0.0f) { pv = 0.0f; }
          if(pa < 0.0f) { pa = 0.0f; }
          ctrl_pos_prof(pv, pa);
      }

      /* ---- Feedforward 1st(90) / 2nd(88) ----
       * 换算: 统一用 /100, 和 Position PID(80/82/84) 的系数保持一致 ——
       * 上位机调参时所有增益同一比例, 不会出现"这个除4那个除100"的混乱。
       * (官方对 FF 用 /4、对 PID 用 /128、/65536、/16 各不相同, 但那些
       *  是对应真机内部无量纲增益; 我们的内部增益单位不同, 只求自身一致。)
       *   1st(90) = 速度前馈,  对应我们的 s_pkv * s_pref_d
       *   2nd(88) = 加速度前馈, 对应我们的 s_pka * s_pref_dd
       * 都是基于【期望轨迹】的导数, 所以只有启用 Profile Velocity(112)
       * 走轨迹规划时才有意义 —— 直接跳变时 s_pref_d/dd 为 0, 前馈不起作用。
       * 注意: ctrl 里的 s_kff 是母线电压补偿, 和这两个无关, 别混。 */
      if(addr <= 91u && end > 88u)
      {
          ctrl_pos_set_ff((float)ct_read_le(90u, 2u) / 100.0f,   /* 速度前馈 */
                          (float)ct_read_le(88u, 2u) / 100.0f);  /* 加速度前馈 */
      }

      /* ---- 增益寄存器(76~85): 数值 = 内部增益 x 10 ----
       * 都是 2 字节寄存器, 逐字节写时中间值无意义, 所以在这里成组应用。
       * 单元换算: internal = raw / 100 (统一系数 x100, 分辨率 0.01)。 */
      if(addr <= 85u && end > 76u)
      {
          float k = 1.0f / 100.0f;
          ctrl_vel_set_gains((float)ct_read_le(78u,2u) * k,   /* Vel P */
                             (float)ct_read_le(76u,2u) * k);  /* Vel I */
          ctrl_pos_set_gains((float)ct_read_le(84u,2u) * k,   /* Pos P */
                             (float)ct_read_le(82u,2u) * k,   /* Pos I */
                             (float)ct_read_le(80u,2u) * k);  /* Pos D */
      }

      /* 电压限值(32/34) 同步给 ctrl, 用于 Hardware Error 的过压/欠压判断 */
      if((addr <= 35u && end > 32u) || (addr <= 39u && end > 34u))
      {
          ctrl_set_volt_limits((uint16_t)ct_read_le(34u, 2u),
                               (uint16_t)ct_read_le(32u, 2u));
      }

      if(addr <= 37u && end > 36u)
      {
          int32_t v = ct_read_le(36u, 2u);
          int32_t p = v;
          if(p < 0)   { p = 0; }
          if(p > 885) { p = 885; }
          if(p != v)
          {
              s_ct_ovr[36] = (uint8_t)((uint16_t)p & 0xFFu);
              s_ct_ovr[37] = (uint8_t)((uint16_t)p >> 8);
              ct_mark(36u); ct_mark(37u);
          }
          dxl_apply_goal_pwm_effective();
      }

      if(addr <= 39u && end > 38u)
      {
          int32_t v = ct_read_le(38u, 2u);
          int32_t cv = v;
          if(cv < 0)    { cv = 0; }
          if(cv > 2500) { cv = 2500; }
          if(cv != v)   /* 超范围: 把钳制后的值写回覆盖区, 让回读与实际一致 */
          {
              s_ct_ovr[38] = (uint8_t)((uint16_t)cv & 0xFFu);
              s_ct_ovr[39] = (uint8_t)((uint16_t)cv >> 8);
              ct_mark(38u); ct_mark(39u);
          }
          /* 速度/位置/PWM 模式直接作为电流上限；mode 0 这里也是过载
           * 保护阈值；mode 5 由 Goal Current 与 Current Limit 取较小值。 */
          ctrl_vel_set_imax((uint16_t)cv);
          dxl_apply_goal_current_effective();
      }
      if(addr <= 31u && end > 31u)
      {
          int32_t v = ct_read_le(31u, 1u);
          if(v < 0)   { v = 0; }
          if(v > 100) { v = 100; }
          ctrl_set_temp_limit((uint16_t)(v * 10));   /* 内部单位 0.1C */
      }

      if(addr <= 119u && end > 116u)
      {
          int32_t v = ct_read_le(116u, 4u);

          /* 单圈模式(3): 目标钳在 Min/Max Position Limit 之间 —— XL330 行为。
           * 控制表里 Max Position Limit(48) 默认 4095, Min Position Limit(52) 默认 0,
           * 范围都是 0~4095。原来这两个寄存器只有默认值、没有任何地方使用,
           * 所以任何目标都被原样接受, 与真机不一致。
           * 扩展模式(4) 是线性多圈, 不受这两个限位约束。 */
          if(s_op_mode == 3u)
          {
              int32_t lo = ct_read_le(52u, 4u);
              int32_t hi = ct_read_le(48u, 4u);
              if(lo < 0)    { lo = 0; }
              if(lo > 4095) { lo = 4095; }
              if(hi < 0)    { hi = 0; }
              if(hi > 4095) { hi = 4095; }
              if(lo > hi)   { int32_t t = lo; lo = hi; hi = t; }
              if(v < lo)    { v = lo; }
              if(v > hi)    { v = hi; }
          }

          /* 不折最短路径 —— 与真实 Dynamixel 一致: 直接用原始误差。 */
          /* 【用"原始差值"换算连续编码器目标】
           * 主机给的 Goal Position 在【报告坐标】里(含 homing 偏置、单圈回绕)。
           * 若直接算 v = goal + homing, 有两种情况会断掉连续性:
           *   - homing 很大: 90->180 得 4090->4180, 跨 4096 边界;
           *   - homing 为负: homing=-3000 时 goal=90 得 -2910, 与当前连续
           *     位置差上万, 电机会转很久(实测走出 -5012 counts)。
           * 正确做法: 差值在【报告坐标】里求(原始差值, 不折最短路径),
           * 再叠加到当前连续编码器位置:
           *   enc_goal = enc_cur + (goal_报告 - 当前报告)
           * 不设 homing 时与原来完全等价(100->4000 仍是正向 3900);
           * 设了 homing 时差值自动正确(90->180 就是 +90)。
           * Present Position 的显示仍在 dxl_position_now() 里按模式回绕。 */
          {
              int32_t cur_rep  = dxl_position_now();      /* 当前报告坐标 */
              int32_t delta    = v - cur_rep;             /* 原始差值, 不折 */
              int32_t enc_goal = enc_continuous() + delta;
              float   deg      = (float)enc_goal * 360.0f / 4096.0f;
              if(ctrl_pos_prof_vel() > 0.0f) { ctrl_pos_goto(deg); }
              else                           { ctrl_pos_set_ref(deg); }
          }
      }

    /* Drive Mode bit3: 任一本事务写入的 Goal Value 成功生效后，如果当前
     * 未使能扭矩就自动使能。放在最后确保 Goal 本身已先应用。 */
    dxl_goal_torque_update(addr, end);
}

/* ==================== 控制表备份实现 ==================== */

static uint32_t dxl_backup_crc32(const uint8_t *data, uint32_t len)
{
    uint32_t crc = 0xFFFFFFFFu;
    uint32_t i;

    while(len != 0u)
    {
        crc ^= *data++;
        for(i = 0u; i < 8u; i++)
        {
            crc = (crc >> 1) ^ ((crc & 1u) ? 0xEDB88320u : 0u);
        }
        len--;
    }
    return crc ^ 0xFFFFFFFFu;
}

static uint8_t dxl_backup_record_valid(const dxl_backup_t *r)
{
    if(r->magic != DXL_BACKUP_MAGIC)       { return 0u; }
    if(r->version != DXL_BACKUP_VERSION)   { return 0u; }
    if(r->payload_len != DXL_BACKUP_PAYLOAD_LEN) { return 0u; }
    if(r->crc32 != dxl_backup_crc32((const uint8_t *)r, DXL_BACKUP_CRC_COVER))
    {
        return 0u;
    }
    return 1u;
}

static void dxl_backup_read_slot(uint8_t slot, dxl_backup_t *out)
{
    const void *addr = (const void *)(DXL_BACKUP_ADDR +
                                      (uint32_t)slot * DXL_BACKUP_SLOT_SIZE);
    (void)memcpy(out, addr, sizeof(dxl_backup_t));
}

static uint8_t dxl_backup_find_latest(dxl_backup_t *out)
{
    uint8_t  i, found = 0u, best_slot = 0xFFu;
    uint32_t best_seq = 0u;
    dxl_backup_t tmp;

    for(i = 0u; i < DXL_BACKUP_SLOTS; i++)
    {
        dxl_backup_read_slot(i, &tmp);
        if(dxl_backup_record_valid(&tmp) == 0u) { continue; }
        if((found == 0u) || (tmp.seq > best_seq))
        {
            found = 1u;
            best_seq = tmp.seq;
            best_slot = i;
            if(out != NULL) { (void)memcpy(out, &tmp, sizeof(dxl_backup_t)); }
        }
    }
    (void)best_slot;
    return found;
}

static void dxl_backup_scan_ready(void)
{
    s_backup_ready = dxl_backup_find_latest(NULL) ? 1u : 0u;
}

static void dxl_backup_init(void)
{
    dxl_backup_scan_ready();
}

static void dxl_backup_capture_range(dxl_backup_t *r, uint16_t off,
                                     uint16_t addr, uint16_t len)
{
    uint16_t k;
    uint8_t  b;

    for(k = 0u; k < len; k++)
    {
        b = 0u;
        (void)dxl_table_get((uint16_t)(addr + k), &b);
        r->payload[off + k] = b;
    }
}

static void dxl_backup_restore_range(const dxl_backup_t *r, uint16_t off,
                                     uint16_t addr, uint16_t len)
{
    uint16_t k;

    for(k = 0u; k < len; k++)
    {
        s_ct_ovr[addr + k] = r->payload[off + k];
        ct_mark((uint16_t)(addr + k));
    }
}

static uint8_t dxl_backup_erase_slot(uint8_t slot)
{
    uint32_t addr = DXL_BACKUP_ADDR + (uint32_t)slot * DXL_BACKUP_SLOT_SIZE;
    uint32_t i;

    __disable_irq();
    FLASH_Unlock_Fast();
    FLASH_ErasePage_Fast(addr);
    FLASH_Lock_Fast();
    __enable_irq();

    for(i = 0u; i < (DXL_BACKUP_SLOT_SIZE / 4u); i++)
    {
        volatile const uint32_t *p =
            (volatile const uint32_t *)(addr + i * 4u);
        if(*p != DXL_CFG_ERASED_WORD) { return 0u; }
    }
    return 1u;
}

static uint8_t dxl_backup_program_slot(uint8_t slot, const dxl_backup_t *rec)
{
    uint32_t addr = DXL_BACKUP_ADDR + (uint32_t)slot * DXL_BACKUP_SLOT_SIZE;

    __disable_irq();
    FLASH_Unlock_Fast();
    FLASH_ProgramPage_Fast(addr, (uint32_t *)rec);
    FLASH_Lock_Fast();
    __enable_irq();

    return (memcmp((const void *)addr, rec, sizeof(dxl_backup_t)) == 0u) ? 1u : 0u;
}

/* 由当前生效的控制表生成一份备份；EEPROM 和 RAM 都只取当前值。
 * 返回 1 = 已把新记录写入备份页，0 = Flash 操作失败。 */
static uint8_t dxl_backup_write_current(void)
{
    static dxl_backup_t rec;
    dxl_backup_t tmp;
    uint8_t  v0, v1, target;
    uint32_t seq0 = 0u, seq1 = 0u, seq;

    dxl_backup_read_slot(0u, &tmp);
    v0 = dxl_backup_record_valid(&tmp);
    seq0 = v0 ? tmp.seq : 0u;

    dxl_backup_read_slot(1u, &tmp);
    v1 = dxl_backup_record_valid(&tmp);
    seq1 = v1 ? tmp.seq : 0u;

    if(v0 != 0u && v1 != 0u)
    {
        target = (seq0 <= seq1) ? 0u : 1u;   /* 覆盖较旧的一份，保留最新 */
    }
    else if(v0 != 0u) { target = 1u; }
    else              { target = 0u; }

    seq = (seq0 > seq1) ? seq0 : seq1;
    if(seq == 0xFFFFFFFFu) { seq = 1u; }
    else                    { seq++; }

    (void)memset(&rec, 0xFF, sizeof(rec));
    rec.magic       = DXL_BACKUP_MAGIC;
    rec.version     = DXL_BACKUP_VERSION;
    rec.payload_len = DXL_BACKUP_PAYLOAD_LEN;
    rec.seq         = seq;

    dxl_backup_capture_range(&rec, BK_OFF_EEPROM,   0u,   DXL_EEPROM_LEN);
    dxl_backup_capture_range(&rec, BK_OFF_VEL_GAINS, 76u, 4u);
    dxl_backup_capture_range(&rec, BK_OFF_POS_GAINS, 80u, 6u);
    dxl_backup_capture_range(&rec, BK_OFF_FF,        88u, 4u);
    dxl_backup_capture_range(&rec, BK_OFF_PROFILE,   108u, 8u);
    dxl_backup_capture_range(&rec, BK_OFF_INDIRECT,  168u, 56u);
    dxl_backup_capture_range(&rec, BK_OFF_CUSTOM,    148u, 14u);
    rec.crc32 = dxl_backup_crc32((const uint8_t *)&rec, DXL_BACKUP_CRC_COVER);

    if(dxl_backup_erase_slot(target) == 0u) { return 0u; }
    if(dxl_backup_program_slot(target, &rec) == 0u) { return 0u; }
    s_backup_ready = 1u;
    return 1u;
}

/* Startup Configuration bit1：把备份的 RAM 项写回覆盖层，并重新下发到控制层。
 * 必须在 dxl_reset_goal_limits() 的模式默认复位之后调用。 */
static void dxl_backup_restore_ram(void)
{
    dxl_backup_t rec;

    if(dxl_backup_find_latest(&rec) == 0u) { return; }

    dxl_backup_restore_range(&rec, BK_OFF_VEL_GAINS, 76u, 4u);
    dxl_backup_restore_range(&rec, BK_OFF_POS_GAINS, 80u, 6u);
    dxl_backup_restore_range(&rec, BK_OFF_FF,        88u, 4u);
    dxl_backup_restore_range(&rec, BK_OFF_PROFILE,   108u, 8u);
    dxl_backup_restore_range(&rec, BK_OFF_INDIRECT,  168u, 56u);
    dxl_backup_restore_range(&rec, BK_OFF_CUSTOM,    148u, 14u);

    /* 复用正常 WRITE 的换算/夹紧逻辑下发到控制环。四个区间均不含 Goal，
     * 不会因 dxl_goal_torque_update 意外打开扭矩。 */
    dxl_apply_goals(76u, 10u);       /* Velocity PI / Position PID */
    dxl_apply_goals(88u, 4u);        /* Feedforward */
    dxl_apply_goals(108u, 8u);       /* Profile Acceleration/Velocity */
    dxl_apply_goals(148u, 14u);      /* 自定义 RAM 参数 + 电流环参数 */
}

/* Restore EEPROM (0x20 P1=2)：把备份的 EEPROM 快照写回覆盖层，置 dirty，
 * 由 dxl_cfg_poll 先落盘再复位。ID/Baud 不能在回包前改，所以这里保留当前
 * s_id/s_baud；重启后 dxl_cfg_load() 会从恢复后的配置加载新的 ID/Baud。 */
static uint8_t dxl_backup_restore_eeprom(void)
{
    dxl_backup_t rec;
    uint16_t a;

    if(dxl_backup_find_latest(&rec) == 0u) { return 0u; }

    for(a = 0u; a < DXL_EEPROM_LEN; a++)
    {
        if((ct_attr[a] & 0x02u) == 0u) { continue; }
        s_ct_ovr[a] = rec.payload[BK_OFF_EEPROM + a];
        ct_mark(a);
    }

    s_cfg_torque_pending = 0u;
    s_cfg_dirty    = 1u;
    s_cfg_dirty_ms = (uint16_t)(DXL_WD_NOW_MS() - DXL_CFG_SETTLE_MS);
    s_cfg_retry    = 0u;
    s_restore_eeprom_reboot_req = 1u;
    return 1u;
}

/* ---------------- 事务式写入 ----------------
 * 所有 WRITE/SYNC_WRITE/BULK_WRITE/ACTION 先把本帧要写的目标地址和值收集起来，
 * 完整验证地址、权限、ROM Lock、范围和映射目标后，再按原顺序统一提交。
 * 任一字节失败则整帧不生效，避免多字节寄存器留下半写值或误触发 OTA。
 * Indirect Data 的目标在收集阶段解析；本帧内对 Indirect Address 的修改用影子
 * 映射跟踪。OTA(167=1) 只在整帧成功且确实写到 167 时执行。
 */
#define DXL_TX_ITEMS_MAX 64u
#define DXL_TX_SEGS_MAX  32u
#define DXL_TX_FLAG_DATA_RAM 0x01u  /* 间接自映射到 224~251: 直接写 RAM */
#define DXL_TX_FLAG_INDIRECT 0x02u  /* 目标来自 Indirect Data */

typedef struct {
    uint16_t addr;
    uint8_t  val;
    uint8_t  flags;
} dxl_tx_item_t;

typedef struct {
    uint16_t addr;
    uint16_t len;
    uint8_t  first;            /* 本段第一个 item 在 items[] 中的下标 */
} dxl_tx_seg_t;

typedef struct {
    dxl_tx_item_t items[DXL_TX_ITEMS_MAX];
    dxl_tx_seg_t  segs[DXL_TX_SEGS_MAX];
    uint8_t map[56];           /* Indirect Address 1..28 的影子 */
    uint8_t item_n;
    uint8_t seg_n;
    uint8_t torque;            /* 按本事务顺序模拟的 Torque Enable */
    uint8_t ota;               /* 1 = 本帧成功写入 167=1 */
    uint8_t error;             /* 0 = 整帧可提交 */
} dxl_tx_t;

static dxl_tx_t s_wtx;

static uint8_t dxl_tx_validate(uint16_t addr, uint8_t val)
{
    /* 官方 Secondary ID 语义: 副 ID 只能修改 RAM 区, 不能修改 EEPROM。 */
    if((s_req_secondary != 0u) && (addr < 64u)) { return DXL_ERR_ACCESS; }

    /* 写 167=1 只登记 OTA 意图；关扭矩/复位要等整帧成功后再执行。 */
    if(addr == OTA_TRIGGER_ADDR)
    {
        return (val == 1u) ? 0u : DXL_ERR_DATA_LIMIT;
    }

    /* 手册: Bus Watchdog 超时后, Goal 值(100/102/104/116) 变为只读,
     * 写入返回 Data Range Error。写 Bus Watchdog(98)=0 可清除该状态。 */
    if(g_wd_tripped != 0u)
    {
        if((addr >= 100u && addr <= 103u) ||
           (addr >= 104u && addr <= 107u) ||
           (addr >= 116u && addr <= 119u))
        {
            return DXL_ERR_DATA_RANGE;
        }
    }
    if(addr >= 256u || (ct_attr[addr] & 1u) == 0u) { return DXL_ERR_DATA_RANGE; }
    if((ct_attr[addr] & 2u) == 0u)                 { return DXL_ERR_ACCESS; }

    /* EEPROM 区(0~63): 按本事务顺序模拟的 Torque=0 才允许 */
    if((addr < 64u) && (s_wtx.torque != 0u)) { return DXL_ERR_ACCESS; }

    if(addr >= 168u && addr <= 223u)
    {
        /* 目标只能是 RAM 区 64~251；16 位值高字节恒为 0，低字节范围 64~251。 */
        if((addr & 1u) == 0u)
        {
            if(val < 64u || val > 251u) { return DXL_ERR_DATA_LIMIT; }
        }
        else
        {
            if(val != 0u) { return DXL_ERR_DATA_LIMIT; }
        }
    }

    /* 单字节寄存器的范围检查 */
    switch(addr)
    {
        case DXL_ADDR_ID:            if(val > 252u)            { return DXL_ERR_DATA_LIMIT; } break;
        case DXL_ADDR_BAUD_RATE:     if(val > 6u)              { return DXL_ERR_DATA_LIMIT; } break;
        case DXL_ADDR_RETURN_DELAY:  if(val > 254u)            { return DXL_ERR_DATA_LIMIT; } break;
        case DXL_ADDR_DRIVE_MODE:    if(val > 13u)             { return DXL_ERR_DATA_LIMIT; } break;
        case DXL_ADDR_OP_MODE:       if(val > 16u)             { return DXL_ERR_DATA_LIMIT; } break;
        case 60u:                    if(val > 3u)              { return DXL_ERR_DATA_LIMIT; } break;
        case DXL_ADDR_PROTOCOL_TYPE: if(val < 2u || val > 22u) { return DXL_ERR_DATA_LIMIT; } break;
        case DXL_ADDR_TEMP_LIMIT:    if(val > 100u)            { return DXL_ERR_DATA_LIMIT; } break;
        /* Max/Min Voltage Limit: 低字节 30~150，高字节恒为 0。 */
        case 32u: case 34u:          if(val < 30u || val > 150u) { return DXL_ERR_DATA_LIMIT; } break;
        case 33u: case 35u:          if(val != 0u)             { return DXL_ERR_DATA_LIMIT; } break;
        case 36u: case 37u:          break;                       /* PWM Limit: 0~885 */
        /* Secondary ID(12): 0~252 启用, 253~255 关闭; 允许写任意字节。 */
        case 64u: case 65u:          if(val > 1u)              { return DXL_ERR_DATA_LIMIT; } break;
        case 68u:                    if(val > 2u)              { return DXL_ERR_DATA_LIMIT; } break;
        case 148u:                   if(val > 1u)              { return DXL_ERR_DATA_LIMIT; } break;
        case 153u: case 154u: case 155u:
                                     if(val > 100u)            { return DXL_ERR_DATA_LIMIT; } break;
        case DXL_ADDR_BUS_WATCHDOG:  if(val > 127u)            { return DXL_ERR_DATA_LIMIT; } break;
        default: break;
    }
    return 0u;
}

static void dxl_tx_begin(void)
{
    uint8_t i, b;
    s_wtx.item_n = 0u;
    s_wtx.seg_n  = 0u;
    s_wtx.ota    = 0u;
    s_wtx.error  = 0u;
    s_wtx.torque = (uint8_t)(ctrl_enabled() ? 1u : 0u);
    for(i = 0u; i < 56u; i++)
    {
        b = 0u;
        (void)dxl_table_get((uint16_t)(168u + i), &b);
        s_wtx.map[i] = b;
    }
}

static void dxl_tx_segment(uint16_t addr, uint16_t len)
{
    if(s_wtx.error != 0u) { return; }
    if(s_wtx.seg_n >= DXL_TX_SEGS_MAX)
    {
        s_wtx.error = DXL_ERR_DATA_LENGTH;
        return;
    }
    s_wtx.segs[s_wtx.seg_n].addr  = addr;
    s_wtx.segs[s_wtx.seg_n].len   = len;
    s_wtx.segs[s_wtx.seg_n].first = s_wtx.item_n;
    s_wtx.seg_n++;
}

static void dxl_tx_byte(uint32_t addr, uint8_t val)
{
    uint16_t target;
    uint8_t  flags = 0u;
    uint8_t  e;

    if(s_wtx.error != 0u) { return; }
    if(s_wtx.item_n >= DXL_TX_ITEMS_MAX)
    {
        s_wtx.error = DXL_ERR_DATA_LENGTH;
        return;
    }
    if(addr >= 256u)
    {
        s_wtx.error = DXL_ERR_DATA_RANGE;
        return;
    }

    /* ---- Indirect Data(224~251) 写转发 ----
     * 写到 Indirect Data N 等于写到 Indirect Address N 指向的地址。
     * 目标为 224~251 时直接写对应 Indirect Data 的 RAM 字节。 */
    if(addr >= 224u && addr <= 251u)
    {
        uint8_t idx = (uint8_t)(addr - 224u);
        target = (uint16_t)(s_wtx.map[2u * idx] |
                           ((uint16_t)s_wtx.map[2u * idx + 1u] << 8));
        if(target >= 224u && target <= 251u)
        {
            flags = DXL_TX_FLAG_DATA_RAM;
        }
        else if(target < 64u || target > 251u)
        {
            s_wtx.error = DXL_ERR_DATA_RANGE;
            return;
        }
        else
        {
            e = dxl_tx_validate(target, val);
            if(e != 0u) { s_wtx.error = e; return; }
            flags = DXL_TX_FLAG_INDIRECT;
        }
    }
    else
    {
        target = (uint16_t)addr;
        e = dxl_tx_validate(target, val);
        if(e != 0u) { s_wtx.error = e; return; }
    }

    s_wtx.items[s_wtx.item_n].addr  = target;
    s_wtx.items[s_wtx.item_n].val   = val;
    s_wtx.items[s_wtx.item_n].flags = flags;
    s_wtx.item_n++;

    /* 本帧内对 Indirect Address 的修改要影响后续 Indirect Data 的目标解析 */
    if(((flags & DXL_TX_FLAG_DATA_RAM) == 0u) &&
       (target >= 168u) && (target <= 223u))
    {
        s_wtx.map[target - 168u] = val;
    }

    /* 模拟本事务执行到这里的 Torque 状态，用于后续 EEPROM 的 ROM Lock 校验。
     * 保存期间的 Torque Enable=1 实际会延后，因此不能在这里置为 1。 */
    if(((flags & DXL_TX_FLAG_DATA_RAM) == 0u) &&
       (target == DXL_ADDR_TORQUE_ENABLE))
    {
        if(val == 0u) { s_wtx.torque = 0u; }
        else if(s_cfg_saving == 0u) { s_wtx.torque = 1u; }
    }

    if(((flags & DXL_TX_FLAG_DATA_RAM) == 0u) &&
       (target == OTA_TRIGGER_ADDR) && (val == 1u))
    {
        s_wtx.ota = 1u;
    }
}

static void dxl_tx_abort(uint8_t err)
{
    if(s_wtx.error == 0u) { s_wtx.error = err; }
}

static void dxl_table_apply(uint16_t addr, uint8_t val, uint8_t flags)
{
    if((flags & DXL_TX_FLAG_DATA_RAM) != 0u)
    {
        s_ct_ovr[addr] = val;
        ct_mark(addr);
        return;
    }
    if(addr == OTA_TRIGGER_ADDR) { return; }

    s_ct_ovr[addr] = val;
    ct_mark(addr);

    /* 【关键】EEPROM 区(地址 0~63)变了就要落盘, 不能只认 ID/Baud/RDT/
     * OpMode/DriveMode 这五个 —— Current Limit(38)、PWM Limit(36)、
     * 电压限值(32/34)、Temperature Limit(31)、Velocity Limit(44)、
     * 位置限值(48/52) 全都在这块区域里, 以前改了只存在 RAM,
     * 掉电就回默认值(用户实测反馈)。这里按地址统一判断。 */
    if(addr < 64u)
    {
        s_cfg_dirty    = 1u;
        s_cfg_dirty_ms = DXL_WD_NOW_MS();   /* 记下最后一次改动时刻 */
    }

    /* ---- 副作用 ---- */
    switch(addr)
    {
        case DXL_ADDR_RETURN_DELAY:
            s_rdt_next    = (uint16_t)((uint16_t)val * 2u);
            s_rdt_pending = 1u;      /* 应答发完再生效 */
            s_cfg_dirty = 1u;
            break;

        case DXL_ADDR_ID:
            s_id = val;
            s_cfg_dirty = 1u;
            break;

        case DXL_ADDR_BAUD_RATE:
            s_baud = val;
            s_baud_pending = (uint8_t)(val + 1u);   /* 应答发完再切 */
            s_cfg_dirty = 1u;
            break;

        case DXL_ADDR_TORQUE_ENABLE:
            /* 手册: 在 Position Control Mode 下使能扭矩时, Present Position
             * 会重置为一圈内的绝对值 -> 内部把连续位置重基准到 th14。 */
            if(s_cfg_saving != 0u)
            {
                if(val != 0u) { s_cfg_torque_pending |= 3u; }
                else          { s_cfg_torque_pending = 0u; ctrl_set_enable(0u); }
                break;
            }
            s_cfg_torque_pending = 0u;
            if(val != 0u && s_op_mode == 3u) { dxl_rebase_keep_ref(); }
            ctrl_set_enable(val);
            /* 注意: 这里绝对不能去改 Goal Position(位置目标)。
             * 主机常见操作是"先设目标, 再使能", 如果在使能时把目标对齐到
             * 当前位置, 就会把用户刚设的目标冲掉 -> 表现成"设了目标不动"。
             * "上电时目标 = 当前位置" 的对齐放在 dxl_init() 里做一次即可。 */
            break;

        case DXL_ADDR_OP_MODE:
        {
            uint8_t cm = dxl_opmode_to_ctrl(val);
            if(cm != 0xFFu)
            {
                if((s_cfg_saving != 0u) && (cm != ctrl_mode()))
                {
                    s_cfg_torque_pending = 0u;
                }
                ctrl_set_mode(cm);
            }
            s_op_mode = val;
            s_cfg_dirty = 1u;
            /* 模式 4(Extended Position) 才是真多圈绝对定位。
             * 模式 4/5 都用多圈; 单圈(3)也用连续反馈，只是显示回绕。 */
            {
                uint8_t multi = (val == 4u || val == 5u) ? 1u : 0u;
                ctrl_pos_set_multiturn(multi);
                g_dxl_ext_pos = dxl_is_position_mode(val);
                if(val == 3u) { dxl_rebase_keep_ref(); }   /* 切到位置模式: 重基准 */
            }
            dxl_reset_goal_limits();
            break;
        }

        case DXL_ADDR_DRIVE_MODE:
            /* bit0 = 方向反转; 其余位(Profile 相关)暂未实现, 原样保存 */
            g_drive_dir   = (uint8_t)(val & 1u);        /* bit0 方向 */
            s_drive_mode  = val;
            s_cfg_dirty   = 1u;
            break;

        case 62u:                    /* PWM Slope: 输出斜坡, 单位 1.977 mV/ms */
            ctrl_set_pwm_slope(val);
            break;

        case 24u:                    /* Moving Threshold: 同时作为死区的转速门限 */
        {
            /* 单位 0.229 rpm -> rpm。和 Moving(122) 共用同一个门限:
             * "低于这个速度就算停下来了", 语义统一。 */
            int32_t th = (int32_t)(((float)ct_read_le(24u, 4u)) * 0.229f + 0.5f);
            if(th < 1) { th = 1; }
            ctrl_pos_set_vgate((int16_t)th);
            break;
        }

        case 12u:                    /* Secondary ID: 让本机同时响应第二个 ID */
            s_secondary_id = val;
            s_cfg_dirty    = 1u;
            break;

        case 60u:                    /* Startup Configuration: 上电是否自动使能 */
            s_startup_cfg = val;
            s_cfg_dirty   = 1u;
            break;

        case DXL_ADDR_CURRENT_LIMIT:      /* 38, 2 字节: 由调用方保证两字节都写完 */
        case DXL_ADDR_TEMP_LIMIT:         /* 31, 1 字节 */
            break;

        case DXL_ADDR_BUS_WATCHDOG:  /* 98, 1 字节: 0 关闭, 1~127 = n x 20ms */
            s_wd_val     = val;
            s_wd_last_ms = DXL_WD_NOW_MS();
            s_ct_ovr[98] = val;           /* 覆盖值同步: 0 清除错误, 1~127 重新启用 */
            ct_mark(98u);
            break;

        case DXL_ADDR_SHUTDOWN:      /* 63: 哪些错误才停机 */
            ctrl_set_shutdown(val);
            break;

        case DXL_ADDR_LED:
            /* 真正驱动 PA8 心跳灯, 让 Wizard 里点 LED 能看见反应 */
            led_set(val);
            break;

        default:
            break;
    }
}

/* 在多字节事务提交前，按“整帧最终值”校验 Goal PWM/Current 是否超过 Limit。
 * 只在本帧确实写了对应 Goal 时检查；仅降低 Limit 而不写 Goal 仍然允许，
 * 提交后会按新 Limit 立即收窄实际输出，避免出现“Limit 降不下去”的死锁。
 * 同时支持 WRITE / SYNC_WRITE / BULK_WRITE / Indirect / REG_WRITE+ACTION。 */
static uint8_t dxl_tx_goal_limit_check(void)
{
    uint8_t pwm_lim[2], cur_lim[2], goal_pwm[2], goal_cur[2];
    uint8_t pwm_written = 0u, cur_written = 0u;
    uint16_t i;

    (void)dxl_table_get(36u, &pwm_lim[0]);
    (void)dxl_table_get(37u, &pwm_lim[1]);
    (void)dxl_table_get(38u, &cur_lim[0]);
    (void)dxl_table_get(39u, &cur_lim[1]);
    (void)dxl_table_get(100u, &goal_pwm[0]);
    (void)dxl_table_get(101u, &goal_pwm[1]);
    (void)dxl_table_get(102u, &goal_cur[0]);
    (void)dxl_table_get(103u, &goal_cur[1]);

    for(i = 0u; i < s_wtx.item_n; i++)
    {
        const dxl_tx_item_t *it = &s_wtx.items[i];
        if((it->flags & DXL_TX_FLAG_DATA_RAM) != 0u) { continue; }
        switch(it->addr)
        {
            case 36u:  pwm_lim[0]  = it->val; break;
            case 37u:  pwm_lim[1]  = it->val; break;
            case 38u:  cur_lim[0]  = it->val; break;
            case 39u:  cur_lim[1]  = it->val; break;
            case 100u: goal_pwm[0] = it->val; pwm_written = 1u; break;
            case 101u: goal_pwm[1] = it->val; pwm_written = 1u; break;
            case 102u: goal_cur[0] = it->val; cur_written = 1u; break;
            case 103u: goal_cur[1] = it->val; cur_written = 1u; break;
            default: break;
        }
    }

    if(pwm_written != 0u)
    {
        int32_t lim = (int32_t)pwm_lim[0] | ((int32_t)pwm_lim[1] << 8);
        int32_t v   = (int16_t)((uint16_t)goal_pwm[0] |
                                ((uint16_t)goal_pwm[1] << 8));
        if(lim > 885) { lim = 885; }
        if(v > lim || v < -lim) { return DXL_ERR_DATA_LIMIT; }
    }
    if(cur_written != 0u)
    {
        int32_t lim = (int32_t)cur_lim[0] | ((int32_t)cur_lim[1] << 8);
        int32_t v   = (int16_t)((uint16_t)goal_cur[0] |
                                ((uint16_t)goal_cur[1] << 8));
        if(lim > 2500) { lim = 2500; }
        if(v > lim || v < -lim) { return DXL_ERR_DATA_LIMIT; }
    }
    return 0u;
}

static uint8_t dxl_tx_end(void)
{
    uint8_t i;
    uint8_t e;

    if(s_wtx.error != 0u) { return s_wtx.error; }
    e = dxl_tx_goal_limit_check();
    if(e != 0u) { return e; }

    for(i = 0u; i < s_wtx.item_n; i++)
    {
        dxl_table_apply(s_wtx.items[i].addr, s_wtx.items[i].val,
                        s_wtx.items[i].flags);
    }

    for(i = 0u; i < s_wtx.seg_n; i++)
    {
        uint16_t first = s_wtx.segs[i].first;
        uint16_t end   = (uint16_t)(first + s_wtx.segs[i].len);
        uint16_t j;

        if(end > s_wtx.item_n) { end = s_wtx.item_n; }
        for(j = first; j < end; j++)
        {
            if((s_wtx.items[j].flags & DXL_TX_FLAG_INDIRECT) != 0u)
            {
                if(s_wtx.items[j].addr != OTA_TRIGGER_ADDR)
                {
                    dxl_apply_goals(s_wtx.items[j].addr, 1u);
                }
            }
        }
        dxl_apply_goals(s_wtx.segs[i].addr, s_wtx.segs[i].len);
    }

    /* OTA 触发是整帧成功的最后一个副作用：先把目标/自动使能都处理完，
     * 再强制关扭矩并排队复位，确保本次 OTA 复位不会被 Goal 更新重新使能。 */
    if(s_wtx.ota != 0u)
    {
        s_cfg_torque_pending = 0u;
        ctrl_set_enable(0u);
        s_ota_reboot_req = 1u;
    }
    return 0u;
}

/* ---------------- 主循环轮询 ---------------- */
/* 主循环调用: 把排队的应答发出去(不在中断里做) */
void dxl_tx_poll(void)
{
    /* 一轮里把所有"延时已到"的应答全部发完, 不能只发一个。
     *
     * 之前是每次主循环只发一个应答, 而 bus_send_slave_reply() 是阻塞发送
     * (一个 159 字节的整块读应答在 4Mbps 下要约 370us)。主站连发 N 个读时,
     * 应答要 N 轮主循环才排完 -> 总延迟 ≈ N x 370us, 请求越多延迟越大。
     * 这正是"点得越多、指针越迟"的原因。
     */
    uint8_t guard = 0u;

    while(s_txq_cnt > 0u && guard < DXL_TXQ_N)
    {
        uint8_t slot = s_txq_head;
        guard++;

        /* 错峰/广播 PING 的额外等待必须先满足；使用 32 位 20kHz tick
         * 的有符号差值, 可跨 2.5 天回绕, 不依赖 16 位 TIM4 微秒回绕。 */
        if((int32_t)(g_tim2_ticks - s_txq_due[slot]) < 0) { break; }

        /* 非阻塞 Return Delay: 用寄存器 9 的值(值 x 2us), 到点才发 */
        if((uint16_t)(dxl_now_us() - s_txq_ts[slot]) < s_rdt_us) { break; }

        bus_send_slave_reply(s_txq[slot], s_txq_len[slot]);
        s_tx_sent++;
        s_txq_head = (uint8_t)((s_txq_head + 1u) % DXL_TXQ_N);
        s_txq_cnt--;
        s_hdr  = 0u;
        s_rxlen = 0u;
    }

    /* 应答已发完, 现在才应用 Return Delay / 切波特率 */
    if(s_rdt_pending != 0u && s_txq_cnt == 0u)
    {
        s_rdt_us      = s_rdt_next;
        s_rdt_pending = 0u;
    }
    if(s_baud_pending != 0u && s_txq_cnt == 0u)
    {
        uint32_t baud = dxl_baud_from_index((uint8_t)(s_baud_pending - 1u));
        s_baud_pending = 0u;
        if(baud != 0u) { bus_set_baud(baud); }
    }
}

/* ISR 专用: 在 IDLE 中断里排空 */
void dxl_idle_drain(void)
{
    uint8_t c;
    while(bus_drain_byte(&c))
    {
        dxl_rx_byte(c);
    }
}

/* 主循环专用: 直接排空(不关 IDLE, 实测关 IDLE 反而更差) */
void dxl_poll(void)
{
    /* 整个"排空 DMA + 消费接收队列"必须是一个临界区。
     *
     * 原来的做法: bus_drain_dxl() 排完 DMA 就立刻重新打开 IDLE 中断,
     * 之后主循环还在消费 s_rxq 队列, 而 ISR 可以在此时并发入队 ->
     * s_rxq_head / s_rxq_cnt 被并发修改, 可能算出错误的 slot 或读到
     * 半写入的帧。实测后果是偶发发出 LEN=235 的畸形应答, 主站直接丢弃
     * 该帧(表现成"R 指示灯不亮"、"点了没反应")。
     *
     * 这里改成: 关 IDLE 中断 -> 排空 DMA -> 处理完队列 -> 再开中断。
     * DMA 本身不受影响, 这段时间收到的字节仍在环形缓冲里, 下次再处理。
     */
    bus_idle_irq(0u);

    bus_drain_dxl_nolock();

    {
        uint8_t guard = 0u;
        while(s_rxq_cnt > 0u && guard < DXL_RXQ_N)
        {
            uint8_t  slot = s_rxq_head;
            uint16_t flen = s_rxq_len[slot];
            guard++;
            s_rxq_head = (uint8_t)((s_rxq_head + 1u) % DXL_RXQ_N);
            s_rxq_cnt--;
            dxl_handle(s_rxq[slot], flen);
        }
    }

    bus_idle_irq(1u);
}

/* ==================== 配置落盘实现 ==================== */

/* FNV-1a，覆盖 magic + seq + ct + 扩展区，共 200 字节，跳过中间的 crc 字段。 */
static uint32_t dxl_cfg_crc(const dxl_cfg_t *c)
{
    uint32_t h = 0x811C9DC5u;
    const uint8_t *p = (const uint8_t *)c;
    uint16_t i;

    for(i = 0; i < 8u; i++)             /* magic(0..3) + seq(4..7) */
    {
        h ^= (uint32_t)p[i];
        h *= 16777619u;
    }
    for(i = 0; i < (uint16_t)(sizeof(dxl_cfg_t) - 12u); i++)  /* 跳过 crc(8..11) */
    {
        h ^= (uint32_t)p[12u + i];
        h *= 16777619u;
    }
    return h;
}

static uint32_t dxl_cfg_slot_addr(uint16_t slot)
{
    return DXL_CFG_ADDR + (uint32_t)slot * (uint32_t)sizeof(dxl_cfg_t);
}

/* 读一个槽位的 51 个字；用 volatile 重新读 Flash，避免编译器沿用旧缓存。 */
static void dxl_cfg_read(uint16_t slot, dxl_cfg_t *out)
{
    volatile const uint8_t *src =
        (volatile const uint8_t *)dxl_cfg_slot_addr(slot);
    uint8_t *dst = (uint8_t *)out;
    uint32_t i;

    for(i = 0; i < sizeof(dxl_cfg_t); i++)
    {
        dst[i] = src[i];
    }
}

static uint8_t dxl_cfg_slot_erased(uint16_t slot)
{
    volatile const uint32_t *p =
        (volatile const uint32_t *)dxl_cfg_slot_addr(slot);
    uint32_t i;

    for(i = 0; i < DXL_CFG_WORDS; i++)
    {
        if(p[i] != DXL_CFG_ERASED_WORD) { return 0u; }
    }
    return 1u;
}

static uint8_t dxl_cfg_record_valid(const dxl_cfg_t *c)
{
    if(c->magic != DXL_CFG_MAGIC) { return 0u; }
    if(c->crc != dxl_cfg_crc(c))  { return 0u; }
    return 1u;
}

/* 扫描整页：找最新有效记录、有效记录数，以及最后一个被占用的槽位之后的空槽。
 * 正在写但未写完的槽位会因为 magic/CRC 不通过而跳过，但不会阻止后续追加。 */
static void dxl_cfg_scan(void)
{
    dxl_cfg_log_t st;
    uint16_t i;
    uint16_t last_used = 0u;
    uint8_t  any_used = 0u;

    (void)memset(&st, 0, sizeof(st));
    st.latest_slot = 0xFFu;

    for(i = 0; i < DXL_CFG_SLOTS; i++)
    {
        uint8_t erased = dxl_cfg_slot_erased(i);

        if(erased == 0u)
        {
            dxl_cfg_t rec;
            any_used = 1u;
            last_used = i;
            dxl_cfg_read(i, &rec);
            if(dxl_cfg_record_valid(&rec) != 0u)
            {
                st.valid_count++;
                if((st.valid == 0u) ||
                   (rec.seq > st.latest_seq) ||
                   ((rec.seq == st.latest_seq) && (i > st.latest_slot)))
                {
                    st.valid       = 1u;
                    st.latest_seq  = rec.seq;
                    st.latest_slot = i;
                }
            }
        }
    }

    /* 只把最后一个被占用槽位之后的区域当作可写区；中间的坏槽位不回收。 */
    st.next_slot = (any_used != 0u) ? (uint16_t)(last_used + 1u) : 0u;
    s_cfg_log = st;
}

static void dxl_cfg_fail(void)
{
    if(++s_cfg_retry >= DXL_CFG_RETRY_MAX)
    {
        s_cfg_dirty = 0u;
        s_cfg_retry = 0u;
    }
}

/* 擦写 Flash 前的最后一道保险。正常情况下保存只会在 Torque=0 时启动，
 * 且保存期间的使能请求会被延后；这里再防住任何遗漏的使能路径。 */
static void dxl_cfg_force_torque_off(void)
{
    if(ctrl_enabled() != 0u) { ctrl_set_enable(0u); }
}

static uint8_t dxl_cfg_erase_page(void)
{
    uint32_t i;

    dxl_cfg_force_torque_off();
    FLASH_Unlock();
    FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_WRPRTERR);
    if(FLASH_ErasePage(DXL_CFG_ADDR) != FLASH_COMPLETE)
    {
        FLASH_Lock();
        s_cfg_result = 2u;
        return 0u;
    }
    FLASH_Lock();

    /* 擦除后逐字确认整页都变成芯片擦除读值，避免"返回成功但实际没擦干净"。 */
    for(i = 0; i < (DXL_CFG_PAGE_SIZE / 4u); i++)
    {
        volatile const uint32_t *chk =
            (volatile const uint32_t *)(DXL_CFG_ADDR + i * 4u);
        if(*chk != DXL_CFG_ERASED_WORD)
        {
            s_cfg_result = 5u;
            return 0u;
        }
    }
    return 1u;
}

/* magic 故意最后写入，作为"记录完整"的提交标记：
 * 写入中途掉电时 magic 仍是擦除态 0xE339E339，上电扫描不会把半条记录当成有效。 */
static uint8_t dxl_cfg_write_record(uint16_t slot, const dxl_cfg_t *rec)
{
    uint32_t w[DXL_CFG_WORDS];
    uint32_t base = dxl_cfg_slot_addr(slot);
    uint32_t i;

    (void)memcpy(w, rec, sizeof(dxl_cfg_t));

    for(i = 1u; i < DXL_CFG_WORDS; i++)
    {
        /* 擦除态不需要再编程；直接跳过，避免对空白字做无效写入。 */
        if(w[i] != DXL_CFG_ERASED_WORD)
        {
            dxl_cfg_force_torque_off();
            FLASH_Unlock();
            FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_WRPRTERR);
            if(FLASH_ProgramWord(base + i * 4u, w[i]) != FLASH_COMPLETE)
            {
                FLASH_Lock();
                return 3u;
            }
            FLASH_Lock();
        }
        /* 每写一个字就处理一次 DXL 总线：标准编程一个字约 5ms，
         * 若整条 19 字记录一次性写完会阻塞约 95ms，主机读回/下一个
         * 请求会超时。这里把总线服务穿插到字之间。 */
        dxl_poll();
        dxl_tx_poll();
    }
    dxl_cfg_force_torque_off();
    FLASH_Unlock();
    FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_WRPRTERR);
    if(FLASH_ProgramWord(base, w[0]) != FLASH_COMPLETE)
    {
        FLASH_Lock();
        return 3u;
    }
    FLASH_Lock();
    dxl_poll();
    dxl_tx_poll();

    /* 写后逐字回读校验。 */
    for(i = 0; i < DXL_CFG_WORDS; i++)
    {
        volatile const uint32_t *chk =
            (volatile const uint32_t *)(base + i * 4u);
        if(*chk != w[i]) { return 4u; }
    }
    return 1u;
}

static uint8_t dxl_cfg_save(void)
{
    dxl_cfg_t rec;
    dxl_cfg_t latest;
    uint32_t i;
    uint16_t slot;
    uint8_t  b;

    /* 1) 把整个 EEPROM 区(地址 0~63)的当前生效值整体导出。 */
    for(i = 0; i < DXL_EEPROM_LEN; i++)
    {
        b = 0u;
        (void)dxl_table_get((uint16_t)i, &b);
        rec.ct[i] = b;
    }
    rec.magic = DXL_CFG_MAGIC;
    /* 预留区保持芯片擦除态：字读取值为 0xE339E339，字节为 39 E3 39 E3。 */
    for(i = 0; i < sizeof(rec.ext); i += 2u)
    {
        rec.ext[i]      = 0x39u;
        rec.ext[i + 1u] = 0xE3u;
    }

    /* 2) 与最新有效记录比较；内容完全相同就不写。 */
    if(s_cfg_log.valid != 0u)
    {
        dxl_cfg_read(s_cfg_log.latest_slot, &latest);
        if(dxl_cfg_record_valid(&latest) != 0u)
        {
            if((memcmp(rec.ct, latest.ct, sizeof(rec.ct)) == 0) &&
               (memcmp(rec.ext, latest.ext, sizeof(rec.ext)) == 0))
            {
                s_cfg_dirty = 0u;
                s_cfg_retry = 0u;
                s_cfg_result = 1u;
                return 1u;
            }
        }
    }

    /* 3) 序号跨页擦除继续递增；首次写入从 1 开始。 */
    rec.seq = (s_cfg_log.valid != 0u) ? (s_cfg_log.latest_seq + 1u) : 1u;
    if(rec.seq == 0u) { rec.seq = 1u; }
    rec.crc = dxl_cfg_crc(&rec);

    /* 4) 只有页真的满了才擦除；正常保存只追加一个槽位。 */
    if(s_cfg_log.next_slot >= DXL_CFG_SLOTS)
    {
        if(dxl_cfg_erase_page() == 0u)
        {
            dxl_cfg_fail();
            return 0u;
        }
        s_cfg_log.valid       = 0u;
        s_cfg_log.valid_count = 0u;
        s_cfg_log.latest_slot = 0xFFu;
        s_cfg_log.latest_seq  = 0u;
        s_cfg_log.next_slot   = 0u;
    }

    /* 从这一刻起，本次快照已经接管保存工作；保存过程中新到的 EEPROM
     * 写会重新把 dirty 置 1，等本次记录完成后再保存新快照。 */
    s_cfg_dirty = 0u;

    slot = s_cfg_log.next_slot;
    {
        uint8_t wr = dxl_cfg_write_record(slot, &rec);
        if(wr != 1u)
        {
            /* 写入失败的槽位不再复用；重扫 flash 跳过这个半写入槽位。 */
            s_cfg_result = wr;
            s_cfg_dirty = 1u;
            dxl_cfg_scan();
            dxl_cfg_fail();
            return 0u;
        }
    }

    s_cfg_log.valid       = 1u;
    s_cfg_log.latest_slot = slot;
    s_cfg_log.latest_seq  = rec.seq;
    s_cfg_log.next_slot   = (uint16_t)(slot + 1u);
    s_cfg_log.valid_count++;
    s_cfg_retry = 0u;
    s_cfg_result = 1u;
    return 1u;
}

/* 上电加载: 扫描全部槽位，取序号最新的有效记录；没有有效记录就保持默认值。 */
static void dxl_cfg_load(void)
{
    dxl_cfg_t rec;
    uint32_t i;
    uint8_t  b;
    uint8_t  cm;
    uint32_t baud;

    dxl_cfg_scan();
    s_cfg_retry = 0u;
    s_cfg_result = 0u;

    if(s_cfg_log.valid != 0u)
    {
        dxl_cfg_read(s_cfg_log.latest_slot, &rec);
        if(dxl_cfg_record_valid(&rec) != 0u)
        {
            /* 只恢复“已定义且可写”的地址；型号/固件版本等只读项由固件自己提供。
             * ct_attr bit0=已定义/可读, bit1=可写。这里不能只看 bit0，
             * 否则旧配置记录会把 Firmware Version(6) 等只读值覆盖住。 */
            for(i = 0; i < DXL_EEPROM_LEN; i++)
            {
                if((ct_attr[i] & 3u) == 3u)
                {
                    s_ct_ovr[i] = rec.ct[i];
                    ct_mark((uint16_t)i);
                }
            }
        }
    }
    s_cfg_dirty = 0u;

    /* ---- 下面把控制表里的值应用到硬件/控制层 ---- */
    b = 0u;
    (void)dxl_table_get(DXL_ADDR_ID, &b);            s_id = b;
    b = 0u;
    (void)dxl_table_get(DXL_ADDR_BAUD_RATE, &b);     s_baud = b;
    b = 0u;
    (void)dxl_table_get(DXL_ADDR_RETURN_DELAY, &b);
    s_rdt_us      = (uint16_t)((uint16_t)b * 2u);
    s_rdt_next    = s_rdt_us;
    s_rdt_pending = 0u;

    b = 0u;
    (void)dxl_table_get(10u, &b);
    g_drive_dir  = (uint8_t)(b & 1u);
    s_drive_mode = b;                                /* bit3 等运行态也要恢复 */

    b = 3u;
    (void)dxl_table_get(DXL_ADDR_OP_MODE, &b);
    s_op_mode = b;
    cm = dxl_opmode_to_ctrl(b);
    if(cm != 0xFFu) { ctrl_set_mode(cm); }
    {
        uint8_t multi = (b == 4u || b == 5u) ? 1u : 0u;
        g_dxl_ext_pos = dxl_is_position_mode(b);   /* 3/4/5 都用连续反馈 */
        ctrl_pos_set_multiturn(multi);
    }

    /* 把限值与 Shutdown 掩码同步给 ctrl */
    ctrl_set_shutdown((uint8_t)ct_read_le(63u, 1u));
    ctrl_set_temp_limit((uint16_t)(ct_read_le(31u, 1u) * 10u));
    ctrl_set_volt_limits((uint16_t)ct_read_le(34u, 2u),
                         (uint16_t)ct_read_le(32u, 2u));

    baud = dxl_baud_from_index(s_baud);
    if(baud != 0u) { bus_set_baud(baud); }

    /* 【必须从 EEPROM 恢复, 否则掉电即丢】
     * 这两个变量只在写寄存器时赋值(见 dxl_table_apply 的 case 12/60),
     * 之前回退配置代码时漏掉了这里的加载 —— 表现:
     *   - Startup Configuration(60) 设了上电自动使能, 重启却不生效;
     *   - Secondary ID(12) 设了第二个 ID, 重启后只有主 ID 应答。 */
    s_secondary_id = (uint8_t)ct_read_le(12u, 1u);
    s_startup_cfg  = (uint8_t)ct_read_le(60u, 1u);
}

/* Factory Reset 成功后，重启前在备份寄存器写标记；下次启动 main() 闪灯 4 次。 */
static void dxl_set_factory_reset_blink_flag(void)
{
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_PWR | RCC_APB1Periph_BKP, ENABLE);
    PWR_BackupAccessCmd(ENABLE);
    BKP_WriteBackupRegister(BKP_DR1, DXL_FRESET_BLINK_MAGIC1);
    BKP_WriteBackupRegister(BKP_DR2, DXL_FRESET_BLINK_MAGIC2);
}

/* 保存期间收到的 Torque Enable=1 在这里兑现。若同时收到了 REBOOT/OTA/
 * FACTORY_RESET，重启优先，不再短暂上力矩。 */
static void dxl_cfg_apply_pending_torque(void)
{
    uint8_t p = s_cfg_torque_pending;
    s_cfg_torque_pending = 0u;
    if((p & 1u) == 0u) { return; }
    if((s_reboot_req != 0u) || (s_ota_reboot_req != 0u) ||
       (s_factory_reset_req != 0u) ||
       (s_restore_eeprom_reboot_req != 0u))
    {
        return;
    }
    if(((p & 2u) != 0u) && (s_op_mode == 3u)) { dxl_rebase_keep_ref(); }
    ctrl_set_enable(1u);
}

/* 主循环调用: 有脏数据就落盘 */
void dxl_cfg_poll(void)
{
    /* REBOOT(0x08): 等 TX 队列排空(状态包已发出)后真正复位 MCU。
     * 不能在指令处理函数里直接复位 —— 那样状态包会发不出去。 */
    if(s_reboot_req != 0u)
    {
        if(s_txq_cnt == 0u) { s_reboot_req = 0u; NVIC_SystemReset(); }
        return;
    }

    /* 【OTA】等状态包和配置落盘完成，再写 BKP 标志并复位。
     * Bootloader 看到 BKP_DR3/DR4 的 magic 后进入升级模式。 */
    if(s_ota_reboot_req != 0u)
    {
        if(s_txq_cnt != 0u) { return; }
        if(s_cfg_dirty == 0u)
        {
            s_ota_reboot_req = 0u;
            RCC_APB1PeriphClockCmd(RCC_APB1Periph_PWR | RCC_APB1Periph_BKP, ENABLE);
            PWR_BackupAccessCmd(ENABLE);
            BKP_WriteBackupRegister(BKP_DR3, OTA_BKP_MAGIC1);
            BKP_WriteBackupRegister(BKP_DR4, OTA_BKP_MAGIC2);
            NVIC_SystemReset();
        }
        /* dirty != 0 时继续走下面正常的配置落盘流程。 */
    }

    if(s_cfg_dirty != 0u)
    {
        /* 去抖: 距最后一次改动不足 SETTLE_MS 就先别擦 —— 主机可能还在连着写。
         * 正常写入路径不在这里, 所以不会拖慢任何应答。 */
        if((uint16_t)(DXL_WD_NOW_MS() - s_cfg_dirty_ms) < DXL_CFG_SETTLE_MS) { return; }

        /* 保存必须由 Torque=0 触发；如果主机在去抖期间重新使能，
         * 就保留 dirty，等扭矩关闭后再保存。 */
        if(ctrl_enabled() != 0u) { return; }

        s_cfg_torque_pending = 0u;
        s_cfg_saving = 1u;
        {
            uint8_t save_ok = dxl_cfg_save();
            s_cfg_saving = 0u;
            /* 保存期间被延后的 Torque Enable 在这里执行；保存期间 flash
             * 不再继续擦写，CPU 可以安全地上力矩。 */
            dxl_cfg_apply_pending_torque();
            if(save_ok == 0u)
            {
                /* 3 次重试都失败: 不要把未落盘的状态当成成功重启 */
                if(s_cfg_dirty == 0u) { s_factory_reset_req = 0u; }
                return;
            }
        }
        /* 保存过程中内嵌的 DXL 处理可能又修改了 EEPROM；
         * 新 dirty 需要等下一轮去抖后另写一条记录。 */
        if(s_cfg_dirty != 0u) { return; }
    }

    /* Control Table Backup(0x20) 的 EEPROM 恢复：
     * 恢复后的 EEPROM 必须先通过正常配置日志落盘，再允许重启。 */
    if(s_restore_eeprom_reboot_req != 0u)
    {
        if((s_cfg_dirty == 0u) && (s_txq_cnt == 0u))
        {
            s_restore_eeprom_reboot_req = 0u;
            NVIC_SystemReset();
        }
    }

    if(s_factory_reset_req != 0u)
    {
        s_factory_reset_req = 0u;
        dxl_set_factory_reset_blink_flag();
        s_reboot_req = 1u;
    }
}

/* 按 Operating Mode 决定"速度环电流限幅"的来源(与 XL330 一致):
 *   mode 5 (Current-based Position) -> Goal Current(102)
 *   其他模式(1 速度 / 3 位置 / 4 多圈 / 16 PWM) -> Current Limit(38)
 * mode 0 (Current Control) 不用这个函数, Goal Current 直接就是电流给定。 */
static int32_t dxl_eff_cur_limit(void)
{
    if(s_op_mode == 5u)
    {
        /* mode 5: Goal Current 是当前上限，但不能超过 Current Limit。 */
        int32_t v = dxl_goal_current_effective();
        return (v < 0) ? -v : v;
    }
    return dxl_current_limit_code();
}

/* 切换 Operating Mode 时以及上电时，给 Goal Current/Goal PWM 设置默认值。
 *
 * XL330 手册写的是把所有模式的 Goal PWM/Current 都复位到 Limit。但
 * Current Control(0) 的 Goal Current 是直接电流给定，PWM Control(16)
 * 的 Goal PWM 是直接占空比给定；若默认给到 Limit，切模式后一使能就会
 * 满输出。因此这里对两个“直接输出模式”使用安全值 0：
 *   mode 0  -> Goal Current = 0，Goal PWM 仍保留 PWM Limit 作为输出上限
 *   mode 16 -> Goal PWM = 0，Goal Current 仍保留 Current Limit 作为限幅
 * 其他模式里的 Goal PWM/Current 只是限幅基准，仍复位到对应 Limit。
 * Goal Velocity(104) 保持不复位。 */
static void dxl_reset_goal_limits(void)
{
    int32_t ilim = ct_read_le(38u, 2u);     /* Current Limit(38) */
    int32_t plim = ct_read_le(36u, 2u);     /* PWM Limit(36) */
    int32_t gcur;
    int32_t gpwm;

    if(ilim < 0)    { ilim = 0; }
    if(ilim > 2500) { ilim = 2500; }
    if(plim < 0)    { plim = 0; }
    if(plim > 885)  { plim = 885; }

    gcur = (s_op_mode == 0u) ? 0 : ilim;
    gpwm = (s_op_mode == 16u) ? 0 : plim;

    s_ct_ovr[102] = (uint8_t)((uint16_t)gcur & 0xFFu);
    s_ct_ovr[103] = (uint8_t)((uint16_t)gcur >> 8);
    ct_mark(102u); ct_mark(103u);

    s_ct_ovr[100] = (uint8_t)((uint16_t)gpwm & 0xFFu);
    s_ct_ovr[101] = (uint8_t)((uint16_t)gpwm >> 8);
    ct_mark(100u); ct_mark(101u);

    if(s_op_mode == 0u) { ctrl_set_ref_ma(0); }
    ctrl_vel_set_imax((uint16_t)dxl_eff_cur_limit());
    ctrl_set_limit((uint16_t)((plim * 1000) / 885));   /* 885 -> 1000permil */
    /* 【必须同步 PWM 模式的输出状态】
     * PWM 模式改成"状态驱动"后, s_goal_duty 只在写 Goal PWM(100) 时更新。
     * 开机/切模式时这里是直接写覆盖表的, 不调 ctrl_set_duty() 的话
     * s_goal_duty 会停在 0 —— 表现: 保存成 PWM 模式后重启, Op Mode 读回
     * 16、Goal PWM 读回 885, 但使能后 Present PWM = 0 完全没输出。 */
    ctrl_set_duty((int16_t)((gpwm * 1000) / 885));

    /* Velocity Limit(44): 单位 0.229 rpm, 作为位置环输出速度的上限。
     * 它同样是 EEPROM 基准, 换模式时生效。转换成 rpm:
     *   rpm = value * 0.229 */
    {
        int32_t vlim = ct_read_le(44u, 4u);
        int32_t rpm;
        if(vlim < 0)    { vlim = 0; }
        if(vlim > 2047) { vlim = 2047; }
        rpm = (vlim * 229) / 1000;                 /* 0.229 rpm/单位 */
        if(rpm < 1) { rpm = 1; }
        ctrl_pos_set_vmax((uint16_t)rpm);
    }

    /* ================= 手册要求: 切模式时还要重置下面三项 ================= */
    /* ① 轨迹规划器 + Profile 值重置为 0
     *    手册: "The Profile Velocity(112), Profile Acceleration(108): Reset to '0'"
     *    我们的语义: Profile Velocity = 0 表示【不做插值、目标直接生效】,
     *    与 XL330 默认值(108=0, 112=0)一致, 也就是默认关闭轨迹规划。 */
    traj_cancel();                       /* 停掉可能在跑的轨迹 */
    {
        uint8_t k;
        for(k = 0u; k < 4u; k++)
        {
            s_ct_ovr[108u + k] = 0u;     /* Profile Acceleration = 0 */
            s_ct_ovr[112u + k] = 0u;     /* Profile Velocity = 0 */
            ct_mark((uint16_t)(108u + k));
            ct_mark((uint16_t)(112u + k));
        }
    }
    ctrl_pos_prof(0.0f, 0.0f);           /* 同步到控制层 */

    /* ② Gains 恢复默认(方案1: 所有模式用同一组, 与上电默认一致)
     *    手册: "Gains, such as Velocity PI(76,78); Position PID(80,82,84);
     *           Feedforward(88,90), will be reset fitting to a selected mode."
     *    表内单位 = 内部增益 x 100:
     *      76 Vel I 600 -> 6.00    78 Vel P 3000 -> 30.00
     *      80 Pos D  50 -> 0.50    82 Pos I  200 -> 2.00    84 Pos P  800 ->  8.00
     *      88 FF2nd 0             90 FF1st 0 */
    {
        static const uint16_t gdef[7][2] = {
            {76u,  600u}, {78u, 3000u}, {80u,   50u}, {82u,  200u},
            {84u,  800u}, {88u,    0u}, {90u,    0u}
        };
        uint8_t i;
        for(i = 0u; i < 7u; i++)
        {
            uint16_t a = gdef[i][0];
            uint16_t v = gdef[i][1];
            s_ct_ovr[a]      = (uint8_t)(v & 0xFFu);
            s_ct_ovr[a + 1u] = (uint8_t)(v >> 8);
            ct_mark(a);
            ct_mark((uint16_t)(a + 1u));
        }
    }
    ctrl_vel_set_gains(30.0f, 6.0f);                    /* Vel P, Vel I */
    ctrl_pos_set_gains(8.0f, 2.0f, 0.5f);               /* Pos P, Pos I, Pos D */
    ctrl_pos_set_ff(0.0f, 0.0f);                        /* FF1st, FF2nd */

    /* Goal Velocity(104) 在切模式时不会被复位；重新应用一次，保证
     * 切回速度模式或限值变化后，速度环使用的是按 Velocity Limit 钳位后的值。 */
    dxl_apply_goal_velocity();
}

/* ---- P3: Bus Watchdog 轮询, 主循环调用 ----
 * 超过 Bus Watchdog(98) x 20ms 没收到有效指令 -> 关扭矩。 */
void dxl_wd_poll(void)
{
    uint8_t  v = s_wd_val;
    uint16_t now;

    if(v == 0u) { g_wd_tripped = 0u; return; }

    /* 手册: 仅在 Torque Enable = 1 时监控通信间隔 */
    if(!ctrl_enabled()) { s_wd_last_ms = DXL_WD_NOW_MS(); return; }

    now = DXL_WD_NOW_MS();
    if((uint16_t)(now - s_wd_last_ms) > (uint16_t)((uint32_t)v * 20u))
    {
        if(g_wd_tripped == 0u)
        {
            g_wd_tripped   = 1u;
            /* 手册: 超时后 Bus Watchdog(98) 本身变成 -1 (Error Status),
             * 而读寄存器时【覆盖表优先】, 所以必须直接改覆盖值,
             * 只在 case 里特判是读不到的。 */
            s_ct_ovr[98]   = 0xFFu;
            ct_mark(98u);
            s_cfg_torque_pending = 0u;
            ctrl_set_enable(0u);          /* 掉扭矩 */
        }
    }
}

/* 当前生效的波特率(用于 Sync Read 的错峰时隙计算) */
static uint32_t dxl_baud_now(void)
{
    uint32_t b = dxl_baud_from_index(s_baud);
    return (b != 0u) ? b : 4000000u;
}

/* 按控制表里 Operating Mode(11) 的当前值, 重新应用到控制层。
 * 用于 dxl_init(): dxl_cfg_load() 已按 EEPROM 设过模式, 但后面
 * ctrl_set_mode(CTRL_MODE_POSITION) 会把它覆盖成位置模式 ——
 * 导致"控制表读回 Op Mode=16(PWM), 行为却像位置模式"。 */
static void dxl_reapply_opmode(void)
{
    uint8_t op = 3u;
    uint8_t cm;
    (void)dxl_table_get(DXL_ADDR_OP_MODE, &op);
    s_op_mode = op;
    cm = dxl_opmode_to_ctrl(op);
    if(cm != 0xFFu) { ctrl_set_mode(cm); }
    {
        uint8_t multi = (op == 4u || op == 5u) ? 1u : 0u;
        g_dxl_ext_pos = dxl_is_position_mode(op);
        ctrl_pos_set_multiturn(multi);
    }
}

/* 上电自动使能前, 把非位置模式的目标值全部清 0。
 * 仅供 dxl_init() 使用 —— 切模式时仍按手册把 Goal 设成 Limit, 两者不冲突。
 * 涉及: Goal PWM(100) / Goal Current(102) / Goal Velocity(104) */
static void dxl_safe_startup_goals(void)
{
    uint8_t k;
    uint8_t op = 3u;
    (void)dxl_table_get(DXL_ADDR_OP_MODE, &op);
    if(op == 3u || op == 4u || op == 5u) { return; }   /* 位置类模式无需处理 */
    for(k = 0u; k < 2u; k++)
    {
        s_ct_ovr[100u + k] = 0u;  ct_mark((uint16_t)(100u + k));   /* Goal PWM */
        s_ct_ovr[102u + k] = 0u;  ct_mark((uint16_t)(102u + k));   /* Goal Current */
    }
    for(k = 0u; k < 4u; k++)
    {
        s_ct_ovr[104u + k] = 0u;  ct_mark((uint16_t)(104u + k));   /* Goal Velocity */
    }
    ctrl_set_duty(0);
    ctrl_vel_set_ref(0.0f);
    ctrl_set_ref_ma(0);
}
