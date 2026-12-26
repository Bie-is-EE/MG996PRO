#include "mg_cal.h"
#include "sensor.h"

#include <string.h>

#define MG_CAL_ADDR          0x0800EE00u
#define MG_CAL_SLOT_SIZE     0x100u
#define MG_CAL_SLOTS         2u
#define MG_CAL_MAGIC         0x4C41434Du   /* 写入顺序 "MCAL" */
#define MG_CAL_VERSION       1u
#define MG_CAL_FLAG_VALID    0x01u
#define MG_CAL_FLAG_INVERT   0x02u
#define MG_CAL_CRC_OFF       252u
#define MG_CAL_ERASED_WORD   0xE339E339u
#define MG_CAL_DEFAULT_ZERO  (2048u * 16u)

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t flags;
    uint32_t seq;
    uint16_t cur_zero_q4;
    uint16_t cur_zero_mag_q4;
    uint8_t  reserved[236];
    uint32_t crc32;                 /* 覆盖前 252 字节 */
} mg_cal_record_t;

typedef char mg_cal_record_size_check[
    (sizeof(mg_cal_record_t) == MG_CAL_SLOT_SIZE) ? 1 : -1];

volatile uint8_t g_mg_enc_invert = 0u;

static uint8_t  s_mg_cal_valid = 0u;
static uint8_t  s_mg_cal_invert = 0u;
static uint16_t s_mg_cal_zero_q4 = MG_CAL_DEFAULT_ZERO;
static uint16_t s_mg_cal_mag_q4 = 0u;

static uint32_t mg_cal_crc32(const uint8_t *data, uint32_t len)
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

static uint32_t mg_cal_slot_addr(uint8_t slot)
{
    return MG_CAL_ADDR + (uint32_t)slot * MG_CAL_SLOT_SIZE;
}

static void mg_cal_read_slot(uint8_t slot, mg_cal_record_t *out)
{
    const void *src = (const void *)mg_cal_slot_addr(slot);
    (void)memcpy(out, src, sizeof(mg_cal_record_t));
}

static uint8_t mg_cal_record_well_formed(const mg_cal_record_t *r)
{
    if(r->magic != MG_CAL_MAGIC)     { return 0u; }
    if(r->version != MG_CAL_VERSION) { return 0u; }
    if(r->crc32 != mg_cal_crc32((const uint8_t *)r, MG_CAL_CRC_OFF))
    {
        return 0u;
    }
    return 1u;
}

static uint8_t mg_cal_find_latest(mg_cal_record_t *out)
{
    uint8_t i, found = 0u;
    uint32_t best_seq = 0u;
    mg_cal_record_t tmp;

    for(i = 0u; i < MG_CAL_SLOTS; i++)
    {
        mg_cal_read_slot(i, &tmp);
        if(mg_cal_record_well_formed(&tmp) == 0u) { continue; }
        if((found == 0u) || (tmp.seq > best_seq))
        {
            found = 1u;
            best_seq = tmp.seq;
            if(out != NULL) { (void)memcpy(out, &tmp, sizeof(*out)); }
        }
    }
    return found;
}

static uint8_t mg_cal_erase_slot(uint8_t slot)
{
    uint32_t addr = mg_cal_slot_addr(slot);
    uint32_t i;

    __disable_irq();
    FLASH_Unlock_Fast();
    FLASH_ErasePage_Fast(addr);
    FLASH_Lock_Fast();
    __enable_irq();

    for(i = 0u; i < (MG_CAL_SLOT_SIZE / 4u); i++)
    {
        volatile const uint32_t *p =
            (volatile const uint32_t *)(addr + i * 4u);
        if(*p != MG_CAL_ERASED_WORD) { return 0u; }
    }
    return 1u;
}

static uint8_t mg_cal_program_slot(uint8_t slot, const mg_cal_record_t *rec)
{
    uint32_t addr = mg_cal_slot_addr(slot);

    __disable_irq();
    FLASH_Unlock_Fast();
    FLASH_ProgramPage_Fast(addr, (uint32_t *)rec);
    FLASH_Lock_Fast();
    __enable_irq();

    return (memcmp((const void *)addr, rec, sizeof(*rec)) == 0u) ? 1u : 0u;
}

/* 写入新记录；只擦目标槽，另一槽（通常是最新有效记录）保持不动。 */
static uint8_t mg_cal_write(uint16_t flags, uint16_t zero_q4,
                            uint16_t mag_q4)
{
    static mg_cal_record_t rec;
    mg_cal_record_t tmp;
    uint8_t  v0, v1, target;
    uint32_t seq0 = 0u, seq1 = 0u, seq;

    mg_cal_read_slot(0u, &tmp);
    v0 = mg_cal_record_well_formed(&tmp);
    seq0 = v0 ? tmp.seq : 0u;

    mg_cal_read_slot(1u, &tmp);
    v1 = mg_cal_record_well_formed(&tmp);
    seq1 = v1 ? tmp.seq : 0u;

    if((v0 != 0u) && (v1 != 0u))
    {
        target = (seq0 <= seq1) ? 0u : 1u;
    }
    else if(v0 != 0u) { target = 1u; }
    else              { target = 0u; }

    seq = (seq0 > seq1) ? seq0 : seq1;
    if(seq == 0xFFFFFFFFu) { seq = 1u; }
    else                   { seq++; }

    (void)memset(&rec, 0xFF, sizeof(rec));
    rec.magic           = MG_CAL_MAGIC;
    rec.version         = MG_CAL_VERSION;
    rec.flags           = flags;
    rec.seq             = seq;
    rec.cur_zero_q4     = zero_q4;
    rec.cur_zero_mag_q4 = mag_q4;
    rec.crc32 = mg_cal_crc32((const uint8_t *)&rec, MG_CAL_CRC_OFF);

    if(mg_cal_erase_slot(target) == 0u) { return 0u; }
    return mg_cal_program_slot(target, &rec);
}

uint8_t mg_cal_init(void)
{
    mg_cal_record_t rec = {0};

    s_mg_cal_valid = 0u;
    s_mg_cal_invert = 0u;
    s_mg_cal_zero_q4 = (uint16_t)MG_CAL_DEFAULT_ZERO;
    s_mg_cal_mag_q4 = 0u;

    if(mg_cal_find_latest(&rec) != 0u &&
       (rec.flags & MG_CAL_FLAG_VALID) != 0u)
    {
        s_mg_cal_valid = 1u;
        s_mg_cal_invert =
            (uint8_t)((rec.flags & MG_CAL_FLAG_INVERT) ? 1u : 0u);
        s_mg_cal_zero_q4 = rec.cur_zero_q4;
        s_mg_cal_mag_q4 = rec.cur_zero_mag_q4;
    }

    g_mg_enc_invert = s_mg_cal_invert;
    sens_cur_set_zero_q4(s_mg_cal_zero_q4, s_mg_cal_mag_q4);
    return s_mg_cal_valid;
}

uint8_t mg_cal_save(uint8_t invert, uint16_t cur_zero_q4,
                    uint16_t cur_zero_mag_q4)
{
    uint16_t flags = MG_CAL_FLAG_VALID;

    if(invert != 0u) { flags |= MG_CAL_FLAG_INVERT; }
    if(mg_cal_write(flags, cur_zero_q4, cur_zero_mag_q4) == 0u) { return 0u; }

    /* 记录已落盘。生效值在下次启动时由 mg_cal_init() 加载。 */
    s_mg_cal_valid = 1u;
    s_mg_cal_invert = (uint8_t)(invert ? 1u : 0u);
    s_mg_cal_zero_q4 = cur_zero_q4;
    s_mg_cal_mag_q4 = cur_zero_mag_q4;
    return 1u;
}

uint8_t mg_cal_clear(void)
{
    /* 写一条更新序号的“无效校准”记录，避免擦除两个槽时掉电后
     * 又回到旧校准。 */
    if(mg_cal_write(0u, (uint16_t)MG_CAL_DEFAULT_ZERO, 0u) == 0u)
    {
        return 0u;
    }
    s_mg_cal_valid = 0u;
    s_mg_cal_invert = 0u;
    s_mg_cal_zero_q4 = (uint16_t)MG_CAL_DEFAULT_ZERO;
    s_mg_cal_mag_q4 = 0u;
    return 1u;
}

uint8_t  mg_cal_valid(void)            { return s_mg_cal_valid; }
uint8_t  mg_cal_invert(void)           { return s_mg_cal_invert; }
uint16_t mg_cal_cur_zero_q4(void)      { return s_mg_cal_zero_q4; }
uint16_t mg_cal_cur_zero_mag_q4(void)  { return s_mg_cal_mag_q4; }
