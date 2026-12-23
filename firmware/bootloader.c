/******************************************************************************
 * MG996Pro Bootloader
 *
 * 8KB 常驻 Bootloader，位于物理 Flash 0x08000000（代码别名 0x00000000）。
 * 启动后校验 0x08002000 的 App 描述页、App CRC32 和 0x2100 入口跳转布局：
 *   - 描述页有效且没有 OTA 请求：先开一个 1Mbps 救援窗口，再跳转到 App
 *   - 跳转前必须关闭 USART1/DMA1_Channel5/TIM2 并清理挂起标志，避免
 *     Bootloader 的循环 RX DMA 在 App 早期继续覆盖 App 的 RAM
 *   - 救援窗口内收到合法 HELLO：停留在 Bootloader 等待升级
 *   - 描述页无效或 App 收到 DXL 升级命令设置了 BKP 标志：进入 OTA
 *
 * OTA 使用 USART1 半双工 TTL 总线，固定 1Mbps，轻量裸帧：
 *   A5 5A | cmd | seq | len_lo len_hi | payload[len] | crc32(cmd..payload)
 * App 版本不属于 OTA 协议/描述页；App 的 DXL Firmware Version(6) 取编译常量。
 * 写入 App 区使用 WCH 快速页编程（256B/页）。App 描述页最后写入，
 * 中途掉电时描述页无效，下次启动仍会停留在 Bootloader。
 ******************************************************************************/
#include "ch32v20x.h"
#include "system_ch32v20x.h"
#include "ota.h"
#include <string.h>

#define BOOT_BAUD                 1000000u
#define BOOT_RX_TIMEOUT_US        20000u
#define BOOT_SYNC_TIMEOUT_US      10000u
#define BOOT_ERASED_WORD          0xE339E339u
#define BOOT_TX_DELAY_US          20u
#define BOOT_DIR_DELAY_US         1u
#define BOOT_RX_RING              512u
#define BOOT_RESCUE_WINDOW_US     500000u

#define BOOT_OTA_FIRST_PAGE       OTA_HEADER_ADDR_FLASH
#define BOOT_OTA_END_ADDR         0x0800F000u   /* 配置页从 0x0800F000 开始，绝不擦 */

/* s_rx: cmd/seq/len(4B) + payload(最多260B)，后面另读4B CRC */
static uint8_t  s_rx[4u + OTA_MAX_FRAME_PAYLOAD] __attribute__((aligned(4)));
static uint8_t  s_page[OTA_PAGE_SIZE] __attribute__((aligned(4)));
static uint8_t  s_tx[64] __attribute__((aligned(4)));
static uint8_t  s_dma_ring[BOOT_RX_RING] __attribute__((aligned(4)));
static uint16_t s_dma_rd;
static ota_header_t s_hdr;

static ota_begin_t s_begin;
static uint32_t    s_expected_offset;
static uint32_t    s_pages;
static uint8_t     s_active;
static uint8_t     s_app_valid;

/* ------------------------------------------------------------------------- */
/* 基础工具                                                                  */
/* ------------------------------------------------------------------------- */
static uint32_t boot_crc32(const uint8_t *data, uint32_t len)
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

static uint32_t boot_get_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void boot_timer_init(void)
{
    TIM_TimeBaseInitTypeDef t = {0};

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);
    t.TIM_Prescaler     = (uint16_t)(SystemCoreClock / 1000000u - 1u);
    t.TIM_Period        = 0xFFFFu;
    t.TIM_ClockDivision = TIM_CKD_DIV1;
    t.TIM_CounterMode   = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM2, &t);
    TIM2->CNT = 0;
    TIM_Cmd(TIM2, ENABLE);
}

static void boot_delay_us(uint32_t us)
{
    uint16_t t0 = TIM2->CNT;
    while((uint16_t)(TIM2->CNT - t0) < us) { }
}

static void boot_delay_ms(uint32_t ms)
{
    while(ms-- != 0u) { boot_delay_us(1000u); }
}

/* 把 TIM2 的 16 位微秒计数扩展成 32 位；调用间隔必须小于 65.5ms。 */
static uint16_t s_time_last;
static uint32_t s_time_acc;
static void boot_time_reset(void)
{
    s_time_last = TIM2->CNT;
    s_time_acc = 0u;
}

static uint32_t boot_time_us(void)
{
    uint16_t now = TIM2->CNT;
    s_time_acc += (uint16_t)(now - s_time_last);
    s_time_last = now;
    return s_time_acc;
}

/* ------------------------------------------------------------------------- */
/* TTL 总线（USART1 半双工 + PB11 方向）                                     */
/* ------------------------------------------------------------------------- */
static void boot_bus_dir_tx(void) { GPIO_SetBits(GPIOB, GPIO_Pin_11); }
static void boot_bus_dir_rx(void) { GPIO_ResetBits(GPIOB, GPIO_Pin_11); }

static void boot_bus_init(void)
{
    GPIO_InitTypeDef gpio = {0};
    USART_InitTypeDef us = {0};

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB |
                           RCC_APB2Periph_USART1, ENABLE);

    gpio.GPIO_Pin   = GPIO_Pin_9;
    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin   = GPIO_Pin_11;
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_Init(GPIOB, &gpio);

    boot_bus_dir_rx();

    us.USART_BaudRate            = BOOT_BAUD;
    us.USART_WordLength          = USART_WordLength_8b;
    us.USART_StopBits            = USART_StopBits_1;
    us.USART_Parity              = USART_Parity_No;
    us.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    us.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &us);
    USART_HalfDuplexCmd(USART1, ENABLE);
    USART1->CTLR1 |= (1u << 2);          /* RE */
    USART_Cmd(USART1, ENABLE);

    /* 用 DMA 环形缓冲收，4Mbps 下逐字节轮询 RXNE 会来不及处理长帧。 */
    {
        DMA_InitTypeDef dma = {0};
        RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);
        dma.DMA_PeripheralBaseAddr = (uint32_t)(&USART1->DATAR);
        dma.DMA_MemoryBaseAddr     = (uint32_t)s_dma_ring;
        dma.DMA_DIR                = DMA_DIR_PeripheralSRC;
        dma.DMA_BufferSize         = BOOT_RX_RING;
        dma.DMA_PeripheralInc      = DMA_PeripheralInc_Disable;
        dma.DMA_MemoryInc          = DMA_MemoryInc_Enable;
        dma.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
        dma.DMA_MemoryDataSize     = DMA_MemoryDataSize_Byte;
        dma.DMA_Mode               = DMA_Mode_Circular;
        dma.DMA_Priority           = DMA_Priority_VeryHigh;
        dma.DMA_M2M                = DMA_M2M_Disable;

        DMA_Cmd(DMA1_Channel5, DISABLE);
        DMA_Init(DMA1_Channel5, &dma);
        DMA1_Channel5->MADDR = (uint32_t)s_dma_ring;
        DMA_SetCurrDataCounter(DMA1_Channel5, BOOT_RX_RING);
        s_dma_rd = 0u;
        DMA_Cmd(DMA1_Channel5, ENABLE);
        USART_DMACmd(USART1, USART_DMAReq_Rx, ENABLE);
    }
}

static void boot_bus_send(const uint8_t *buf, uint16_t len)
{
    uint16_t i;

    USART1->CTLR1 &= ~(1u << 2);          /* 发送期间关接收，避免半双工自收 */
    boot_bus_dir_tx();
    boot_delay_us(BOOT_TX_DELAY_US);

    for(i = 0u; i < len; i++)
    {
        uint32_t guard = 200000u;
        while((USART1->STATR & USART_FLAG_TXE) == 0u)
        {
            if(--guard == 0u) { break; }
        }
        USART1->DATAR = buf[i];
    }
    {
        uint32_t guard = 200000u;
        while((USART1->STATR & USART_FLAG_TC) == 0u)
        {
            if(--guard == 0u) { break; }
        }
    }

    boot_bus_dir_rx();
    boot_delay_us(BOOT_DIR_DELAY_US);
    USART1->CTLR1 |= (1u << 2);           /* 恢复接收 */
}

/* 跳转 App 前彻底停止 Bootloader 占用的外设。尤其是 Channel5 的循环 RX
 * DMA：它的目标缓冲区之后会被 App 的 .data/.bss 复用，必须确保没有任何
 * 在途或挂起的传输。顺序：先断 DMA 请求，再停 DMA，再复位 USART/TIM2，
 * 最后清 NVIC 挂起和总线方向。 */
static void boot_bus_deinit(void)
{
    USART_DMACmd(USART1, (uint16_t)(USART_DMAReq_Rx | USART_DMAReq_Tx), DISABLE);
    USART_ITConfig(USART1, USART_IT_IDLE, DISABLE);
    USART_ITConfig(USART1, USART_IT_RXNE, DISABLE);

    DMA_Cmd(DMA1_Channel5, DISABLE);
    DMA_DeInit(DMA1_Channel5);
    DMA_ClearFlag(DMA1_FLAG_GL5);

    USART_DeInit(USART1);
    TIM_DeInit(TIM2);

    NVIC_DisableIRQ(USART1_IRQn);
    NVIC_ClearPendingIRQ(USART1_IRQn);
    NVIC_DisableIRQ(DMA1_Channel5_IRQn);
    NVIC_ClearPendingIRQ(DMA1_Channel5_IRQn);
    NVIC_DisableIRQ(TIM2_IRQn);
    NVIC_ClearPendingIRQ(TIM2_IRQn);
    boot_bus_dir_rx();
}

static int boot_rx_byte(uint16_t timeout_us)
{
    uint16_t t0 = TIM2->CNT;

    for(;;)
    {
        uint16_t wr = (uint16_t)(BOOT_RX_RING -
                      DMA_GetCurrDataCounter(DMA1_Channel5));
        if(s_dma_rd != wr)
        {
            uint8_t c = s_dma_ring[s_dma_rd];
            s_dma_rd = (uint16_t)((s_dma_rd + 1u) % BOOT_RX_RING);
            return (int)c;
        }
        if((uint16_t)(TIM2->CNT - t0) > timeout_us) { return -1; }
    }
}

static int boot_rx_byte_until(uint32_t deadline_us)
{
    for(;;)
    {
        if(boot_time_us() >= deadline_us) { return -1; }
        uint16_t wr = (uint16_t)(BOOT_RX_RING -
                      DMA_GetCurrDataCounter(DMA1_Channel5));
        if(s_dma_rd != wr)
        {
            uint8_t c = s_dma_ring[s_dma_rd];
            s_dma_rd = (uint16_t)((s_dma_rd + 1u) % BOOT_RX_RING);
            return (int)c;
        }
    }
}

/* 等到 A5 5A。调用方无其他工作，超时后继续等。 */
static void boot_wait_sync(void)
{
    uint8_t have_a5 = 0u;

    for(;;)
    {
        int c = boot_rx_byte(BOOT_SYNC_TIMEOUT_US);
        if(c < 0) { continue; }
        if(have_a5 != 0u)
        {
            if(c == (int)OTA_SYNC1) { return; }
            have_a5 = (c == (int)OTA_SYNC0) ? 1u : 0u;
        }
        else
        {
            have_a5 = (c == (int)OTA_SYNC0) ? 1u : 0u;
        }
    }
}

/* 返回 1 表示收到并校验通过；0 表示不完整/错误，应重新等同步。 */
static uint8_t boot_rx_frame(void)
{
    uint16_t len;
    uint8_t i;
    uint16_t k;
    uint32_t rx_crc, calc_crc;

    boot_wait_sync();

    for(i = 0u; i < 4u; i++)
    {
        int c = boot_rx_byte(BOOT_RX_TIMEOUT_US);
        if(c < 0) { return 0u; }
        s_rx[i] = (uint8_t)c;
    }
    len = (uint16_t)s_rx[2] | ((uint16_t)s_rx[3] << 8);
    if(len > OTA_MAX_FRAME_PAYLOAD) { return 0u; }

    for(k = 0u; k < len; k++)
    {
        int c = boot_rx_byte(BOOT_RX_TIMEOUT_US);
        if(c < 0) { return 0u; }
        s_rx[4u + k] = (uint8_t)c;
    }
    {
        uint8_t crc_buf[4];
        for(i = 0u; i < 4u; i++)
        {
            int c = boot_rx_byte(BOOT_RX_TIMEOUT_US);
            if(c < 0) { return 0u; }
            crc_buf[i] = (uint8_t)c;
        }
        rx_crc = boot_get_u32(crc_buf);
    }

    calc_crc = boot_crc32(s_rx, (uint32_t)4u + len);
    return (rx_crc == calc_crc) ? 1u : 0u;
}

static void boot_send_frame(uint8_t cmd, uint8_t seq,
                            const uint8_t *payload, uint16_t len)
{
    uint16_t i;
    uint32_t crc;

    s_tx[0] = OTA_SYNC0;
    s_tx[1] = OTA_SYNC1;
    s_tx[2] = (uint8_t)(cmd | OTA_RESP_FLAG);
    s_tx[3] = seq;
    s_tx[4] = (uint8_t)(len & 0xFFu);
    s_tx[5] = (uint8_t)(len >> 8);

    for(i = 0u; i < len; i++) { s_tx[6u + i] = payload[i]; }
    crc = boot_crc32(&s_tx[2], (uint32_t)(4u + len));
    s_tx[6u + len]     = (uint8_t)(crc & 0xFFu);
    s_tx[7u + len]     = (uint8_t)((crc >> 8) & 0xFFu);
    s_tx[8u + len]     = (uint8_t)((crc >> 16) & 0xFFu);
    s_tx[9u + len]     = (uint8_t)((crc >> 24) & 0xFFu);

    boot_bus_send(s_tx, (uint16_t)(10u + len));
}

static void boot_reply(uint8_t cmd, uint8_t seq, uint8_t status)
{
    boot_send_frame(cmd, seq, &status, 1u);
}

/* ------------------------------------------------------------------------- */
/* 备份寄存器：App 收到的升级触发标志                                        */
/* ------------------------------------------------------------------------- */
static void boot_bkp_init(void)
{
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_PWR | RCC_APB1Periph_BKP, ENABLE);
    PWR_BackupAccessCmd(ENABLE);
}

static uint8_t boot_take_ota_flag(void)
{
    if(BKP_ReadBackupRegister(BKP_DR3) == OTA_BKP_MAGIC1 &&
       BKP_ReadBackupRegister(BKP_DR4) == OTA_BKP_MAGIC2)
    {
        BKP_WriteBackupRegister(BKP_DR3, 0u);
        BKP_WriteBackupRegister(BKP_DR4, 0u);
        return 1u;
    }
    return 0u;
}

/* ------------------------------------------------------------------------- */
/* 描述页 / App 校验                                                         */
/* ------------------------------------------------------------------------- */
static uint8_t boot_header_crc_ok(const ota_header_t *h)
{
    ota_header_t t = *h;
    t.header_crc32 = 0u;
    return (boot_crc32((const uint8_t *)&t, sizeof(t)) == h->header_crc32) ? 1u : 0u;
}

/* App 链接在 0x2100，_start 必须是一条跳入当前镜像的 RISC-V JAL。
 * 这不是格式完整性的证明，只用于挡住 Bootloader/Debug/普通数据等明显错镜像。 */
static uint8_t boot_app_entry_ok(uint32_t app_size)
{
    uint32_t insn = *(volatile uint32_t *)OTA_APP_ADDR;
    uint32_t imm;
    int32_t off;

    if(app_size < 8u) { return 0u; }
    if((insn & 0x7Fu) != 0x6Fu || ((insn >> 7) & 0x1Fu) != 0u)
    {
        return 0u;
    }
    if(*(volatile uint32_t *)(OTA_APP_ADDR + 4u) != OTA_APP_ADDR)
    {
        return 0u;
    }
    imm = ((insn >> 31) & 0x1u) << 20;
    imm |= ((insn >> 12) & 0xFFu) << 12;
    imm |= ((insn >> 20) & 0x1u) << 11;
    imm |= ((insn >> 21) & 0x3FFu) << 1;
    if((imm & (1u << 20)) != 0u) { imm |= 0xFFE00000u; }
    off = (int32_t)imm;
    if(off < 4) { return 0u; }
    if((uint32_t)off >= app_size) { return 0u; }
    if(((OTA_APP_ADDR + (uint32_t)off) & 1u) != 0u) { return 0u; }
    return 1u;
}

static uint8_t boot_app_valid(ota_header_t *out)
{
    ota_header_t h;

    memcpy(&h, (const void *)OTA_HEADER_ADDR_FLASH, sizeof(h));
    if(h.magic != OTA_HEADER_MAGIC ||
       h.header_version != OTA_HEADER_VERSION ||
       h.hw_id != OTA_HW_ID ||
       h.app_size == 0u ||
       h.app_size > OTA_APP_MAX_SIZE)
    {
        return 0u;
    }
    if(boot_header_crc_ok(&h) == 0u) { return 0u; }
    if(boot_crc32((const uint8_t *)OTA_APP_ADDR, h.app_size) != h.app_crc32)
    {
        return 0u;
    }
    if(boot_app_entry_ok(h.app_size) == 0u) { return 0u; }
    if(out != 0) { *out = h; }
    return 1u;
}

static void boot_jump_app(void)
{
    typedef void (*app_entry_t)(void) __attribute__((aligned(4)));
    app_entry_t entry = (app_entry_t)OTA_APP_ADDR;

    __disable_irq();
    boot_bus_deinit();
    __asm volatile ("fence.i" ::: "memory");
    entry();
    for(;;) { }
}

/* ------------------------------------------------------------------------- */
/* Flash：WCH 快速页擦除/页编程                                              */
/* ------------------------------------------------------------------------- */
static uint8_t boot_flash_erase_ota(void)
{
    uint32_t addr;

    FLASH_Unlock_Fast();
    for(addr = BOOT_OTA_FIRST_PAGE; addr < BOOT_OTA_END_ADDR; addr += OTA_PAGE_SIZE)
    {
        FLASH_ErasePage_Fast(addr);
        if(*(volatile uint32_t *)addr != BOOT_ERASED_WORD)
        {
            FLASH_Lock_Fast();
            return 0u;
        }
    }
    FLASH_Lock_Fast();
    return 1u;
}

static uint8_t boot_flash_program_page(uint32_t addr, const uint8_t *data)
{
    const uint8_t *src = data;

    /* 帧缓冲区里的数据区不保证 4 字节对齐，先拷到对齐的页缓冲。 */
    memcpy(s_page, src, OTA_PAGE_SIZE);

    FLASH_Unlock_Fast();
    FLASH_ProgramPage_Fast(addr, (uint32_t *)s_page);
    FLASH_Lock_Fast();

    return (memcmp((const void *)addr, s_page, OTA_PAGE_SIZE) == 0u) ? 1u : 0u;
}

static uint8_t boot_flash_write_header(const ota_header_t *h)
{
    FLASH_Unlock_Fast();
    FLASH_ProgramPage_Fast(OTA_HEADER_ADDR_FLASH, (uint32_t *)h);
    FLASH_Lock_Fast();
    return (memcmp((const void *)OTA_HEADER_ADDR_FLASH, h, sizeof(*h)) == 0u) ? 1u : 0u;
}

static void boot_make_header(ota_header_t *h, const ota_begin_t *b)
{
    memset(h, 0xFF, sizeof(*h));
    h->magic          = OTA_HEADER_MAGIC;
    h->header_version = OTA_HEADER_VERSION;
    h->hw_id          = b->hw_id;
    h->app_size       = b->app_size;
    h->app_crc32      = b->app_crc32;
    h->flags          = b->flags;
    h->header_crc32   = 0u;
    h->header_crc32   = boot_crc32((const uint8_t *)h, sizeof(*h));
}

/* ------------------------------------------------------------------------- */
/* OTA 状态和命令                                                            */
/* ------------------------------------------------------------------------- */
static void boot_ota_hello_send(uint8_t seq)
{
    uint8_t p[16];

    memset(p, 0, sizeof(p));
    p[0] = OTA_STATUS_OK;
    p[1] = OTA_PROTO_VERSION;
    p[2] = (uint8_t)(OTA_BOOT_VERSION >> 8);
    p[3] = (uint8_t)(OTA_BOOT_VERSION & 0xFFu);
    p[4] = (uint8_t)(OTA_HW_ID & 0xFFu);
    p[5] = (uint8_t)((OTA_HW_ID >> 8) & 0xFFu);
    p[6] = (uint8_t)((OTA_HW_ID >> 16) & 0xFFu);
    p[7] = (uint8_t)((OTA_HW_ID >> 24) & 0xFFu);
    p[8] = (uint8_t)(OTA_APP_MAX_SIZE & 0xFFu);
    p[9] = (uint8_t)((OTA_APP_MAX_SIZE >> 8) & 0xFFu);
    p[10] = (uint8_t)((OTA_APP_MAX_SIZE >> 16) & 0xFFu);
    p[11] = (uint8_t)((OTA_APP_MAX_SIZE >> 24) & 0xFFu);
    p[12] = s_app_valid;
    boot_send_frame(OTA_CMD_HELLO, seq, p, (uint16_t)sizeof(p));
}

/* 每次 App 正常复位前留出 500ms 救援窗口。
 * 只有完整、CRC 正确的 HELLO 才把 Bootloader 留在升级模式；普通总线噪声
 * 不会延长窗口。窗口结束后没有 HELLO 才跳转 App。 */
static uint8_t boot_rescue_window(void)
{
    uint32_t deadline;
    uint8_t have_a5 = 0u;
    uint8_t hdr[4];
    uint8_t crc_bytes[4];
    uint8_t i;

    boot_time_reset();
    deadline = boot_time_us() + BOOT_RESCUE_WINDOW_US;
    for(;;)
    {
        int c = boot_rx_byte_until(deadline);
        if(c < 0) { return 0u; }
        if(have_a5 == 0u)
        {
            have_a5 = (c == (int)OTA_SYNC0) ? 1u : 0u;
            continue;
        }
        if(c != (int)OTA_SYNC1)
        {
            have_a5 = (c == (int)OTA_SYNC0) ? 1u : 0u;
            continue;
        }

        have_a5 = 0u;
        for(i = 0u; i < 4u; i++)
        {
            int x = boot_rx_byte_until(deadline);
            if(x < 0) { return 0u; }
            hdr[i] = (uint8_t)x;
        }
        if(hdr[0] != OTA_CMD_HELLO || hdr[2] != 0u || hdr[3] != 0u)
        {
            continue;
        }
        for(i = 0u; i < 4u; i++)
        {
            int x = boot_rx_byte_until(deadline);
            if(x < 0) { return 0u; }
            crc_bytes[i] = (uint8_t)x;
        }
        if(boot_crc32(hdr, 4u) != boot_get_u32(crc_bytes))
        {
            continue;
        }
        boot_ota_hello_send(hdr[1]);
        return 1u;
    }
}

static uint8_t boot_cmd_begin(uint8_t seq)
{
    ota_begin_t b;

    if((uint16_t)(s_rx[2] | (s_rx[3] << 8)) != (uint16_t)sizeof(b))
    {
        boot_reply(OTA_CMD_BEGIN, seq, OTA_STATUS_BAD_FRAME);
        return 0u;
    }
    memcpy(&b, &s_rx[4], sizeof(b));

    if(b.hw_id != OTA_HW_ID)
    {
        boot_reply(OTA_CMD_BEGIN, seq, OTA_STATUS_BAD_HW);
        return 0u;
    }
    if(b.app_size == 0u || b.app_size > OTA_APP_MAX_SIZE)
    {
        boot_reply(OTA_CMD_BEGIN, seq, OTA_STATUS_BAD_SIZE);
        return 0u;
    }
    if(boot_flash_erase_ota() == 0u)
    {
        boot_reply(OTA_CMD_BEGIN, seq, OTA_STATUS_FLASH_ERR);
        return 0u;
    }

    s_begin            = b;
    s_expected_offset  = 0u;
    s_pages            = (b.app_size + OTA_PAGE_SIZE - 1u) / OTA_PAGE_SIZE;
    s_active           = 1u;
    s_app_valid        = 0u;
    boot_reply(OTA_CMD_BEGIN, seq, OTA_STATUS_OK);
    return 0u;
}

static uint8_t boot_cmd_data(uint8_t seq)
{
    uint16_t len = (uint16_t)(s_rx[2] | (s_rx[3] << 8));
    uint32_t offset;

    if(len != OTA_DATA_PAYLOAD_LEN)
    {
        boot_reply(OTA_CMD_DATA, seq, OTA_STATUS_BAD_FRAME);
        return 0u;
    }
    if(s_active == 0u)
    {
        boot_reply(OTA_CMD_DATA, seq, OTA_STATUS_BAD_STATE);
        return 0u;
    }
    offset = boot_get_u32(&s_rx[4]);
    if((offset & (OTA_PAGE_SIZE - 1u)) != 0u)
    {
        boot_reply(OTA_CMD_DATA, seq, OTA_STATUS_BAD_OFFSET);
        return 0u;
    }
    if(offset > s_expected_offset)
    {
        boot_reply(OTA_CMD_DATA, seq, OTA_STATUS_BAD_OFFSET);
        return 0u;
    }
    /* 上一页 ACK 丢失后的重发：直接回 OK，不重复写 Flash。 */
    if(offset < s_expected_offset)
    {
        boot_reply(OTA_CMD_DATA, seq, OTA_STATUS_OK);
        return 0u;
    }
    if(offset >= s_pages * OTA_PAGE_SIZE)
    {
        boot_reply(OTA_CMD_DATA, seq, OTA_STATUS_BAD_OFFSET);
        return 0u;
    }
    if(boot_flash_program_page(OTA_APP_ADDR_FLASH + offset, &s_rx[8]) == 0u)
    {
        s_active = 0u;
        boot_reply(OTA_CMD_DATA, seq, OTA_STATUS_FLASH_ERR);
        return 0u;
    }
    s_expected_offset += OTA_PAGE_SIZE;
    boot_reply(OTA_CMD_DATA, seq, OTA_STATUS_OK);
    return 0u;
}

static uint8_t boot_cmd_end(uint8_t seq)
{
    uint32_t crc;

    if(s_active == 0u || s_expected_offset != s_pages * OTA_PAGE_SIZE)
    {
        boot_reply(OTA_CMD_END, seq, OTA_STATUS_BAD_STATE);
        return 0u;
    }
    crc = boot_crc32((const uint8_t *)OTA_APP_ADDR, s_begin.app_size);
    if(crc != s_begin.app_crc32)
    {
        boot_reply(OTA_CMD_END, seq, OTA_STATUS_CRC_ERR);
        return 0u;
    }
    if(boot_app_entry_ok(s_begin.app_size) == 0u)
    {
        s_active = 0u;
        boot_reply(OTA_CMD_END, seq, OTA_STATUS_BAD_IMAGE);
        return 0u;
    }
    boot_make_header(&s_hdr, &s_begin);
    if(boot_flash_write_header(&s_hdr) == 0u ||
       boot_header_crc_ok(&s_hdr) == 0u ||
       boot_app_valid(0) == 0u)
    {
        boot_reply(OTA_CMD_END, seq, OTA_STATUS_FLASH_ERR);
        return 0u;
    }

    s_active = 0u;
    boot_reply(OTA_CMD_END, seq, OTA_STATUS_OK);
    boot_delay_ms(20u);
    NVIC_SystemReset();
    for(;;) { }
}

static void boot_ota_loop(void)
{
    for(;;)
    {
        uint8_t cmd, seq;

        if(boot_rx_frame() == 0u) { continue; }
        cmd = s_rx[0];
        seq = s_rx[1];

        switch(cmd)
        {
            case OTA_CMD_HELLO:
                if((s_rx[2] | (s_rx[3] << 8)) != 0u)
                {
                    boot_reply(cmd, seq, OTA_STATUS_BAD_FRAME);
                    break;
                }
                boot_ota_hello_send(seq);
                break;

            case OTA_CMD_BEGIN:
                boot_cmd_begin(seq);
                break;

            case OTA_CMD_DATA:
                boot_cmd_data(seq);
                break;

            case OTA_CMD_END:
                boot_cmd_end(seq);
                break;

            case OTA_CMD_ABORT:
            case OTA_CMD_REBOOT:
                s_active = 0u;
                boot_reply(cmd, seq, OTA_STATUS_OK);
                boot_delay_ms(20u);
                NVIC_SystemReset();
                for(;;) { }
                break;

            default:
                boot_reply(cmd, seq, OTA_STATUS_BAD_CMD);
                break;
        }
    }
}

int main(void)
{
    uint8_t forced;
    uint8_t valid;

    __disable_irq();
    SystemCoreClockUpdate();
    boot_timer_init();
    boot_bus_init();
    boot_bkp_init();

    forced = boot_take_ota_flag();
    valid  = boot_app_valid(0);
    s_app_valid = valid;

    if(forced == 0u && valid != 0u)
    {
        if(boot_rescue_window() == 0u)
        {
            boot_jump_app();
        }
    }

    boot_ota_loop();
    return 0;
}
