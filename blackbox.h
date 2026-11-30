#ifndef BLACKBOX_H
#define BLACKBOX_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

/* Block, record, and storage layout constants */
#define BL_SIZE     32768U  /* 32 KB raw eMMC block */
#define BL_HDR      32U     /* 32 B block header */
#define REC_HDR     8U      /* 8 B record header */
#define CP_SIZE     512U    /* 512 B checkpoint slot */
#define LOG_BLOCKS  128U    /* Demo eMMC log ring size in blocks */
#define N_SRC       5U      /* IMU, CAN, GPS, PWR, ETH */
#define GAP_LEN     25U     /* 25 B GAP payload (Section 7) */

/* Record types (Section 6) */
enum {
    REC_IMU = 0x01, REC_CAN = 0x02, REC_GPS = 0x03,
    REC_PWR = 0x05, REC_ETH = 0x06, REC_GAP = 0x10,
    REC_BOOT = 0x11, REC_PFAIL = 0x13
};

/* Block header flags (Section 6) */
enum {
    FL_CLEAN_END    = 0x01,
    FL_PREV_UNCLEAN = 0x02
};

/* 32-byte block header (naturally aligned, no padding) */
typedef struct {
    char     magic[4];   /* "BOX3" */
    uint8_t  ver;        /* Version 1 */
    uint8_t  flags;      /* FL_CLEAN_END | FL_PREV_UNCLEAN */
    uint16_t hlen;       /* 32 */
    uint32_t seq;        /* Monotonic block sequence */
    uint32_t boot_id;    /* Boot counter */
    uint64_t base_time;  /* Master timer base (us) */
    uint16_t nrec;       /* Record count in block */
    uint16_t plen;       /* Payload bytes after header */
    uint32_t crc32;      /* CRC32 over header + payload */
} bb_blkhdr_t;

/* 8-byte record header (naturally aligned, no padding) */
typedef struct {
    uint8_t  type;       /* REC_* */
    uint8_t  flags;      /* Reserved */
    uint16_t len;        /* Payload length */
    int32_t  dt;         /* Delta from block base_time (us) */
} bb_rechdr_t;

/* GAP counter kept outside the ring buffer */
typedef struct {
    uint8_t  src;        /* Source record type */
    uint32_t count;      /* Dropped record count */
    uint32_t bytes;      /* Dropped bytes (header + payload) */
    uint64_t t_first;    /* First drop timestamp (us) */
    uint64_t t_last;     /* Last drop timestamp (us) */
} bb_gap_t;

/* Single-producer single-consumer lock-free ring buffer */
typedef struct {
    uint8_t *buf;
    size_t   cap;        /* Power-of-two capacity */
    size_t   head;       /* Producer write offset */
    size_t   tail;       /* Consumer read offset */
    size_t   hi_water;   /* Peak bytes buffered */
    bb_gap_t gap;        /* Overflow tracker */
} bb_ring_t;

/* ring.c */
void   ring_init(bb_ring_t *r, uint8_t *mem, size_t cap, uint8_t src_type);
bool   ring_push(bb_ring_t *r, uint64_t ts, const void *data, uint16_t len);
size_t ring_pop(bb_ring_t *r, uint64_t *ts, void *out, size_t max_len);
bool   ring_pop_gap(bb_ring_t *r, uint8_t out[GAP_LEN]);

/* store.c */
uint32_t bb_crc32(const void *data, size_t len);
void     store_init(void);
void     store_boot(uint32_t cause);
void     store_pack(bb_ring_t rings[N_SRC], uint64_t now_us, bool force_seal);
void     store_power_fail(bb_ring_t rings[N_SRC], uint64_t now_us, bool holdup_ok);
void     store_set_cut(int writes_left);
void     store_corrupt_checkpoints(void);
void     store_flip_bit(uint32_t slot, size_t offset);
bool     store_read_block(uint32_t slot, uint8_t blk[BL_SIZE]);
bool     store_check_block(const uint8_t blk[BL_SIZE], bb_blkhdr_t *hdr);

/* report.c */
typedef struct {
    uint32_t blocks_ok;
    uint32_t missing_seq;
    uint32_t boots;
    uint32_t clean_stops;
    uint32_t unclean_stops;
    uint32_t rec_cnt[N_SRC];
    uint32_t gap_cnt[N_SRC];
} bb_stats_t;

void report_scan(bb_stats_t *st, bool verbose);

#endif