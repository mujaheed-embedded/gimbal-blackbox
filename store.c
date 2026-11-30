#include <string.h>
#include "blackbox.h"

#define CP_MAGIC 0x54504B43U /* "CKPT" */

typedef struct {
    uint32_t magic;
    uint32_t gen;
    uint32_t seq;
    uint32_t slot;
    uint32_t boot_id;
    uint32_t crc32;
    uint8_t  pad[CP_SIZE - 24U];
} bb_ckpt_t;

/* Simulated raw eMMC storage (no file system) */
static uint8_t emmc_cp[2][CP_SIZE];
static uint8_t emmc_disk[LOG_BLOCKS][BL_SIZE];

/* Active RAM block buffer and logger state */
static uint8_t     cur_blk[BL_SIZE];
static bb_blkhdr_t cur_hdr;
static size_t      cur_pos;
static uint32_t    cur_seq;
static uint32_t    cur_boot;
static uint32_t    next_slot;
static uint32_t    cp_gen;
static uint8_t     pending_flags;
static int         cut_writes = -1;
static bool        power_lost = false;

/* Standard IEEE 802.3 CRC32 */
uint32_t bb_crc32(const void *data, size_t len)
{
    const uint8_t *p = (const uint8_t *)data;
    uint32_t crc = 0xFFFFFFFFU;
    for (size_t i = 0; i < len; i++) {
        crc ^= p[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc & 1U) ? ((crc >> 1) ^ 0xEDB88320U) : (crc >> 1);
        }
    }
    return ~crc;
}

static void write_checkpoint(uint32_t seq, uint32_t slot)
{
    if (power_lost) {
        return;
    }
    uint32_t idx = cp_gen & 1U;
    if (cut_writes == 0) {
        /* Simulate torn checkpoint write */
        memset(emmc_cp[idx], 0x55, CP_SIZE / 2U);
        power_lost = true;
        return;
    }
    if (cut_writes > 0) {
        cut_writes--;
    }

    bb_ckpt_t cp;
    memset(&cp, 0, sizeof(cp));
    cp.magic = CP_MAGIC;
    cp.gen = ++cp_gen;
    cp.seq = seq;
    cp.slot = slot;
    cp.boot_id = cur_boot;
    cp.crc32 = bb_crc32(&cp, 20U);
    memcpy(emmc_cp[idx], &cp, sizeof(cp));
}

static bool commit_block(uint8_t extra_flags, bool write_cp)
{
    if (power_lost || cur_hdr.nrec == 0U) {
        return false;
    }

    cur_hdr.flags = (uint8_t)(pending_flags | extra_flags);
    cur_hdr.plen = (uint16_t)(cur_pos - BL_HDR);
    cur_hdr.crc32 = 0U;
    memcpy(cur_blk, &cur_hdr, BL_HDR);
    cur_hdr.crc32 = bb_crc32(cur_blk, BL_SIZE);
    memcpy(cur_blk, &cur_hdr, BL_HDR);

    if (cut_writes == 0) {
        /* Simulate torn block write during power cut */
        memcpy(emmc_disk[next_slot], cur_blk, BL_SIZE / 2U);
        power_lost = true;
        return false;
    }
    if (cut_writes > 0) {
        cut_writes--;
    }

    memcpy(emmc_disk[next_slot], cur_blk, BL_SIZE);
    uint32_t committed_seq = cur_hdr.seq;
    uint32_t committed_slot = next_slot;

    cur_seq++;
    next_slot = (next_slot + 1U) % LOG_BLOCKS;
    pending_flags = 0U;
    cur_pos = 0U;
    memset(&cur_hdr, 0, sizeof(cur_hdr));

    if (write_cp || (committed_seq % 16U) == 0U) {
        write_checkpoint(committed_seq, committed_slot);
    }
    return true;
}

static bool append_record(uint8_t type, uint64_t ts, const void *payload, uint16_t len)
{
    size_t need = REC_HDR + (size_t)len;
    if (need > (BL_SIZE - BL_HDR)) {
        return false;
    }

    if (cur_pos > 0U) {
        int64_t dt = (int64_t)ts - (int64_t)cur_hdr.base_time;
        if ((cur_pos + need) > BL_SIZE || dt > 2000000000LL || dt < -2000000000LL) {
            if (!commit_block(0U, false)) {
                return false;
            }
        }
    }

    if (cur_pos == 0U) {
        memset(cur_blk, 0xFF, BL_SIZE); /* 0xFF padding for unused tail */
        memcpy(cur_hdr.magic, "BOX3", 4U);
        cur_hdr.ver = 1U;
        cur_hdr.flags = 0U;
        cur_hdr.hlen = BL_HDR;
        cur_hdr.seq = cur_seq;
        cur_hdr.boot_id = cur_boot;
        cur_hdr.base_time = ts;
        cur_hdr.nrec = 0U;
        cur_hdr.plen = 0U;
        cur_hdr.crc32 = 0U;
        cur_pos = BL_HDR;
    }

    bb_rechdr_t rh;
    rh.type = type;
    rh.flags = 0U;
    rh.len = len;
    rh.dt = (int32_t)((int64_t)ts - (int64_t)cur_hdr.base_time);

    memcpy(cur_blk + cur_pos, &rh, REC_HDR);
    if (len > 0U && payload != NULL) {
        memcpy(cur_blk + cur_pos + REC_HDR, payload, len);
    }
    cur_pos += need;
    cur_hdr.nrec++;
    return true;
}

void store_init(void)
{
    memset(emmc_cp, 0xFF, sizeof(emmc_cp));
    memset(emmc_disk, 0xFF, sizeof(emmc_disk));
    memset(cur_blk, 0xFF, sizeof(cur_blk));
    memset(&cur_hdr, 0, sizeof(cur_hdr));
    cur_pos = 0U;
    cur_seq = 1U;
    cur_boot = 0U;
    next_slot = 0U;
    cp_gen = 0U;
    pending_flags = 0U;
    cut_writes = -1;
    power_lost = false;
}

bool store_check_block(const uint8_t blk[BL_SIZE], bb_blkhdr_t *hdr)
{
    bb_blkhdr_t tmp;
    uint8_t copy[BL_SIZE];
    memcpy(&tmp, blk, BL_HDR);
    if (memcmp(tmp.magic, "BOX3", 4U) != 0 || tmp.hlen != BL_HDR) {
        return false;
    }
    if ((size_t)tmp.plen > (BL_SIZE - BL_HDR)) {
        return false;
    }
    memcpy(copy, blk, BL_SIZE);
    memset(copy + 28U, 0, 4U); /* Zero crc32 field before computing */
    if (bb_crc32(copy, BL_SIZE) != tmp.crc32) {
        return false;
    }
    if (hdr != NULL) {
        *hdr = tmp;
    }
    return true;
}

bool store_read_block(uint32_t slot, uint8_t blk[BL_SIZE])
{
    if (slot >= LOG_BLOCKS) {
        return false;
    }
    memcpy(blk, emmc_disk[slot], BL_SIZE);
    return true;
}

/* Recover log end from A/B checkpoints (or full scan) and write BOOT record */
void store_boot(uint32_t cause)
{
    power_lost = false;
    cut_writes = -1;
    cur_pos = 0U;
    memset(&cur_hdr, 0, sizeof(cur_hdr));

    bool have_cp = false;
    bb_ckpt_t best_cp;
    memset(&best_cp, 0, sizeof(best_cp));

    for (int i = 0; i < 2; i++) {
        bb_ckpt_t cp;
        memcpy(&cp, emmc_cp[i], sizeof(cp));
        if (cp.magic == CP_MAGIC && bb_crc32(&cp, 20U) == cp.crc32 && cp.slot < LOG_BLOCKS) {
            if (!have_cp || cp.gen > best_cp.gen) {
                best_cp = cp;
                have_cp = true;
            }
        }
    }

    uint32_t last_seq = 0U;
    uint32_t last_slot = 0U;
    uint32_t last_boot = 0U;
    bool last_clean = true;
    bb_blkhdr_t h;

    if (have_cp && store_check_block(emmc_disk[best_cp.slot], &h) && h.seq == best_cp.seq) {
        last_seq = h.seq;
        last_slot = best_cp.slot;
        last_boot = h.boot_id;
        last_clean = (h.flags & FL_CLEAN_END) != 0U;
        cp_gen = best_cp.gen;

        /* Scan forward for newer blocks committed after the checkpoint */
        for (uint32_t step = 1U; step < LOG_BLOCKS; step++) {
            uint32_t idx = (last_slot + 1U) % LOG_BLOCKS;
            if (!store_check_block(emmc_disk[idx], &h) || h.seq != (last_seq + 1U)) {
                break;
            }
            last_seq = h.seq;
            last_slot = idx;
            last_boot = h.boot_id;
            last_clean = (h.flags & FL_CLEAN_END) != 0U;
        }
    } else {
        /* Fallback when both checkpoints are damaged: rebuild from block headers */
        for (uint32_t i = 0U; i < LOG_BLOCKS; i++) {
            if (store_check_block(emmc_disk[i], &h) && h.seq > last_seq) {
                last_seq = h.seq;
                last_slot = i;
                last_boot = h.boot_id;
                last_clean = (h.flags & FL_CLEAN_END) != 0U;
            }
        }
    }

    cur_seq = last_seq + 1U;
    next_slot = (last_seq == 0U) ? 0U : ((last_slot + 1U) % LOG_BLOCKS);
    cur_boot = last_boot + 1U;
    pending_flags = (last_seq > 0U && !last_clean) ? FL_PREV_UNCLEAN : 0U;

    uint32_t boot_payload[4] = { cur_boot, cause, last_seq, (uint32_t)(pending_flags != 0U) };
    append_record(REC_BOOT, 0ULL, boot_payload, sizeof(boot_payload));
}

/* Drain rings in priority order (IMU, CAN, PWR, GPS, ETH) and insert GAPs */
void store_pack(bb_ring_t rings[N_SRC], uint64_t now_us, bool force_seal)
{
    static const uint8_t order[N_SRC] = { 0U, 1U, 3U, 2U, 4U };
    uint8_t payload[1024];
    uint8_t gap_buf[GAP_LEN];

    for (uint32_t k = 0U; k < N_SRC; k++) {
        uint8_t s = order[k];
        if (ring_pop_gap(&rings[s], gap_buf)) {
            append_record(REC_GAP, now_us, gap_buf, GAP_LEN);
        }
        uint64_t ts = 0ULL;
        size_t len = 0U;
        while ((len = ring_pop(&rings[s], &ts, payload, sizeof(payload))) > 0U) {
            append_record(rings[s].gap.src, ts, payload, (uint16_t)len);
        }
    }

    if (force_seal) {
        commit_block(0U, false);
    }
}

/* Execute hold-up flush on power fail (or drop RAM tail if hold-up failed) */
void store_power_fail(bb_ring_t rings[N_SRC], uint64_t now_us, bool holdup_ok)
{
    if (!holdup_ok) {
        power_lost = true;
        return;
    }
    store_pack(rings, now_us, false);
    append_record(REC_PFAIL, now_us, &now_us, sizeof(now_us));
    commit_block(FL_CLEAN_END, true);
}

void store_set_cut(int writes_left)
{
    cut_writes = writes_left;
}

void store_corrupt_checkpoints(void)
{
    memset(emmc_cp, 0x00, sizeof(emmc_cp));
}

void store_flip_bit(uint32_t slot, size_t offset)
{
    if (slot < LOG_BLOCKS && offset < BL_SIZE) {
        emmc_disk[slot][offset] ^= 0x01U;
    }
}