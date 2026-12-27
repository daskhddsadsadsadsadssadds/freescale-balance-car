/**
 * @file    pid_store.c
 * @brief   增益的 Flash 持久化：双页轮换 + CRC32 校验，掉电不丢。
 *
 * 蓝牙调好的参数，断电后要还在，就必须写进 Flash。但 Flash 有两个麻烦：
 *   1. 写之前必须整页擦除（1 KiB），且擦写次数有限；
 *   2. 写的过程中万一断电，可能写坏，下次读出来是垃圾。
 *
 * 解决办法是「双页轮换 + 校验 + 提交标志」，用 F103C8 最后的两个 1 KiB 页：
 *   - 每次 SAVE 写到「另一页」（交替擦写，摊薄磨损），两页总有一页是旧的完整数据；
 *   - 每条记录带 CRC32 校验和 + version + sequence（版本/序号），读的时候
 *     校验不通过就跳过，取 sequence 最新且校验通过的那条；
 *   - 记录最后才写 commit 提交标志，中间任一步断电，旧页仍可加载。
 *
 * 这样无论写的过程在哪一步中断，都能回到上一次「完整有效」的参数，不会读坏。
 * HOST_STORE 宏用于在电脑上模拟这套逻辑做单元测试，避免烧板才能验证。
 */
/* 64 KiB F103C8 最后两个 1 KiB 页。另一页始终保留上次有效记录。 */
#include "pid_store.h"
#include <string.h>
#ifndef HOST_STORE
#include "stm32f1xx_hal.h"
_Static_assert(FLASH_PAGE_SIZE == 1024U, "F103C8 page required");
#endif

typedef struct {
    uint32_t version, sequence;
    Gains data;
    uint32_t crc, commit;
} Record;
_Static_assert(sizeof(Record)==40, "record layout");
#define VERSION 0x50494401U
#define COMMIT 0x51AC0DE5U

#ifdef HOST_STORE
static Record mock[2];
static int fail_after = -1;
static void read_slot(unsigned i, Record *r) { *r = mock[i]; }
#else
static uint32_t address(unsigned i) { return 0x0800F800U + i * FLASH_PAGE_SIZE; }
static void read_slot(unsigned i, Record *r) { memcpy(r,(const void *)address(i),sizeof(*r)); }
#endif

static uint32_t checksum(const Record *r)
{
    const unsigned char *p = (const unsigned char *)r;
    uint32_t crc = 0xFFFFFFFFU;
    for (unsigned i=0; i<32U; ++i)
    {
        crc ^= p[i];
        for (int bit=0; bit<8; ++bit)
            crc = (crc>>1) ^ ((crc&1U) ? 0xEDB88320U : 0U);
    }
    return ~crc;
}

static int latest(Record *out)
{
    int slot = -1;
    for (unsigned i=0; i<2; ++i)
    {
        Record r;
        read_slot(i,&r);
        if (r.commit!=COMMIT || r.version!=VERSION || r.crc!=checksum(&r) ||
            !gains_valid(&r.data)) { continue; }
        if (slot<0 || (uint32_t)(r.sequence-out->sequence)<0x80000000U)
        {
            *out = r;
            slot = (int)i;
        }
    }
    return slot;
}

bool pid_load(Gains *out)
{
    Record r = {0};
    if (latest(&r)<0) { return false; }
    *out = r.data;
    return true;
}

bool pid_save(const Gains *src)
{
    if (!gains_valid(src)) { return false; }
    Record old = {0};
    const int active = latest(&old);
    if (active>=0 && !memcmp(src,&old.data,sizeof(*src))) { return true; }
    const unsigned i = active==0 ? 1U : 0U;
    Record r = {VERSION,old.sequence+1U,*src,0,COMMIT};
    r.crc = checksum(&r);
#ifdef HOST_STORE
    memset(&mock[i],0xFF,sizeof(r));
#else
    if (HAL_FLASH_Unlock()!=HAL_OK) { return false; }
    FLASH_EraseInitTypeDef page = {.TypeErase=FLASH_TYPEERASE_PAGES,
                                   .PageAddress=address(i),.NbPages=1};
    uint32_t error;
    if (HAL_FLASHEx_Erase(&page,&error)!=HAL_OK)
    {
        HAL_FLASH_Lock();
        return false;
    }
#endif
    /* 最后写完成标志，中间任意一步失败时仍能加载旧页。 */
    for (unsigned n=0; n<sizeof(r); n+=2)
    {
        uint16_t half;
        memcpy(&half,(const uint8_t *)&r+n,2);
#ifdef HOST_STORE
        if ((int)n==fail_after) { return false; }
        memcpy((uint8_t *)&mock[i]+n,&half,2);
#else
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD,address(i)+n,half)!=HAL_OK)
        {
            HAL_FLASH_Lock();
            return false;
        }
#endif
    }
#ifndef HOST_STORE
    HAL_FLASH_Lock();
#endif
    Record check;
    read_slot(i,&check);
    return memcmp(&r,&check,sizeof(r))==0;
}
