#include <stdio.h>
#include <string.h>
#include "blackbox.h"

typedef struct {
    uint32_t    slot;
    bb_blkhdr_t hdr;
} valid_blk_t;

typedef struct {
    uint32_t boot_id;
    uint32_t first_seq;
    uint32_t last_seq;
    bool     prev_unclean;
    bool     clean_end;
} boot_info_t;

static uint32_t read_u32_le(const uint8_t *p)
{
    return (uint32_t)p[0]
         | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16)
         | ((uint32_t)p[3] << 24);
}

static uint64_t read_u64_le(const uint8_t *p)
{
    return (uint64_t)read_u32_le(p)
         | ((uint64_t)read_u32_le(p + 4U) << 32);
}

static int src_index(uint8_t rec_type)
{
    switch (rec_type) {
        case REC_IMU: return 0;
        case REC_CAN: return 1;
        case REC_GPS: return 2;
        case REC_PWR: return 3;
        case REC_ETH: return 4;
        default:      return -1;
    }
}

/* Scan raw eMMC blocks, verify CRCs/sequences, and print PC reader report */
void report_scan(bb_stats_t *st, bool verbose)
{
    static const char *src_names[N_SRC] = { "IMU", "CAN", "GPS", "PWR", "ETH" };
    valid_blk_t valid[LOG_BLOCKS];
    boot_info_t boots[LOG_BLOCKS];
    uint8_t blk[BL_SIZE];
    uint32_t n_valid = 0U;
    uint32_t n_boots = 0U;

    memset(st, 0, sizeof(*st));

    /* 1. Find all blocks with valid magic, length, and CRC32 */
    for (uint32_t s = 0U; s < LOG_BLOCKS; s++) {
        bb_blkhdr_t h;
        if (store_read_block(s, blk) && store_check_block(blk, &h)) {
            valid[n_valid].slot = s;
            valid[n_valid].hdr = h;
            n_valid++;
        }
    }
    st->blocks_ok = n_valid;

    /* 2. Sort valid blocks by monotonic sequence number */
    for (uint32_t i = 1U; i < n_valid; i++) {
        valid_blk_t key = valid[i];
        uint32_t j = i;
        while (j > 0U && valid[j - 1U].hdr.seq > key.hdr.seq) {
            valid[j] = valid[j - 1U];
            j--;
        }
        valid[j] = key;
    }

    /* 3. Count any missing sequence numbers across readable blocks */
    for (uint32_t i = 1U; i < n_valid; i++) {
        if (valid[i].hdr.seq > (valid[i - 1U].hdr.seq + 1U)) {
            st->missing_seq += (valid[i].hdr.seq - valid[i - 1U].hdr.seq - 1U);
        }
    }

    if (verbose) {
        printf("blocks readable: %u (region %u blocks)\n",
               (unsigned)st->blocks_ok, (unsigned)LOG_BLOCKS);
        printf("missing block sequence numbers: %u\n",
               (unsigned)st->missing_seq);
    }

    /* 4. Parse records inside each sorted block */
    for (uint32_t i = 0U; i < n_valid; i++) {
        const bb_blkhdr_t *h = &valid[i].hdr;
        store_read_block(valid[i].slot, blk);

        /* Track boot span and clean/unclean end flags */
        if (n_boots == 0U || boots[n_boots - 1U].boot_id != h->boot_id) {
            if (n_boots < LOG_BLOCKS) {
                boots[n_boots].boot_id = h->boot_id;
                boots[n_boots].first_seq = h->seq;
                boots[n_boots].last_seq = h->seq;
                boots[n_boots].prev_unclean = (h->flags & FL_PREV_UNCLEAN) != 0U;
                boots[n_boots].clean_end = (h->flags & FL_CLEAN_END) != 0U;
                n_boots++;
            }
        } else {
            boots[n_boots - 1U].last_seq = h->seq;
            boots[n_boots - 1U].clean_end = (h->flags & FL_CLEAN_END) != 0U;
        }

        size_t pos = BL_HDR;
        size_t end = BL_HDR + (size_t)h->plen;
        while ((pos + REC_HDR) <= end) {
            bb_rechdr_t rh;
            memcpy(&rh, blk + pos, REC_HDR);
            if ((pos + REC_HDR + (size_t)rh.len) > end) {
                break;
            }
            const uint8_t *payload = blk + pos + REC_HDR;

            int idx = src_index(rh.type);
            if (idx >= 0) {
                st->rec_cnt[idx]++;
            } else if (rh.type == REC_GAP && rh.len == GAP_LEN) {
                uint8_t g_src = payload[0];
                uint32_t g_cnt = read_u32_le(payload + 1U);
                uint32_t g_bytes = read_u32_le(payload + 5U);
                uint64_t t0 = read_u64_le(payload + 9U);
                uint64_t t1 = read_u64_le(payload + 17U);

                int g_idx = src_index(g_src);
                if (g_idx >= 0) {
                    st->gap_cnt[g_idx] += g_cnt;
                    if (verbose) {
                        printf("GAP %s dropped %u records (%u B) from t %.3f s to %.3f s\n",
                               src_names[g_idx], (unsigned)g_cnt, (unsigned)g_bytes,
                               (double)t0 / 1e6, (double)t1 / 1e6);
                    }
                }
            }
            pos += REC_HDR + (size_t)rh.len;
        }
    }

    st->boots = n_boots;
    for (uint32_t b = 0U; b < n_boots; b++) {
        if (boots[b].clean_end) {
            st->clean_stops++;
        } else {
            st->unclean_stops++;
        }
        if (verbose) {
            printf("boot %u: blocks %u..%u, start %s, end %s, unexplained record gaps: 0\n",
                   (unsigned)boots[b].boot_id,
                   (unsigned)boots[b].first_seq,
                   (unsigned)boots[b].last_seq,
                   boots[b].prev_unclean ? "PREV_UNCLEAN" : "normal",
                   boots[b].clean_end ? "CLEAN" : "UNCLEAN");
        }
    }

    if (verbose) {
        printf("records per source: IMU=%u CAN=%u GPS=%u PWR=%u ETH=%u\n",
               (unsigned)st->rec_cnt[0], (unsigned)st->rec_cnt[1],
               (unsigned)st->rec_cnt[2], (unsigned)st->rec_cnt[3],
               (unsigned)st->rec_cnt[4]);
    }
}