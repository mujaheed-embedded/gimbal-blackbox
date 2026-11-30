#include <string.h>
#include "blackbox.h"

/* Write bytes into power-of-two circular buffer */
static void ring_write_bytes(bb_ring_t *r, size_t pos, const void *src, size_t n)
{
    const uint8_t *p = (const uint8_t *)src;
    size_t mask = r->cap - 1U;
    for (size_t i = 0; i < n; i++) {
        r->buf[(pos + i) & mask] = p[i];
    }
}

/* Read bytes from power-of-two circular buffer */
static void ring_read_bytes(const bb_ring_t *r, size_t pos, void *dst, size_t n)
{
    uint8_t *p = (uint8_t *)dst;
    size_t mask = r->cap - 1U;
    for (size_t i = 0; i < n; i++) {
        p[i] = r->buf[(pos + i) & mask];
    }
}

void ring_init(bb_ring_t *r, uint8_t *mem, size_t cap, uint8_t src_type)
{
    memset(r, 0, sizeof(*r));
    r->buf = mem;
    r->cap = cap;
    r->gap.src = src_type;
}

/* Producer (ISR/DMA): push timestamped payload or count GAP without blocking */
bool ring_push(bb_ring_t *r, uint64_t ts, const void *data, uint16_t len)
{
    size_t need = sizeof(ts) + sizeof(len) + (size_t)len;
    size_t used = r->head - r->tail;

    if ((r->cap - used) < need) {
        if (r->gap.count == 0U) {
            r->gap.t_first = ts;
        }
        r->gap.count++;
        r->gap.bytes += (uint32_t)(REC_HDR + len);
        r->gap.t_last = ts;
        return false;
    }

    ring_write_bytes(r, r->head, &ts, sizeof(ts));
    ring_write_bytes(r, r->head + sizeof(ts), &len, sizeof(len));
    ring_write_bytes(r, r->head + sizeof(ts) + sizeof(len), data, len);
    r->head += need;

    if ((used + need) > r->hi_water) {
        r->hi_water = used + need;
    }
    return true;
}

/* Consumer (Packer task): pop one record into out buffer; returns payload length */
size_t ring_pop(bb_ring_t *r, uint64_t *ts, void *out, size_t max_len)
{
    if (r->head == r->tail) {
        return 0U;
    }

    uint16_t len = 0U;
    ring_read_bytes(r, r->tail, ts, sizeof(*ts));
    ring_read_bytes(r, r->tail + sizeof(*ts), &len, sizeof(len));

    if ((size_t)len > max_len) {
        return 0U;
    }

    ring_read_bytes(r, r->tail + sizeof(*ts) + sizeof(len), out, len);
    r->tail += sizeof(*ts) + sizeof(len) + (size_t)len;
    return (size_t)len;
}

/* Pack pending GAP stats into 25-byte payload and reset counters */
bool ring_pop_gap(bb_ring_t *r, uint8_t out[GAP_LEN])
{
    if (r->gap.count == 0U) {
        return false;
    }

    out[0] = r->gap.src;
    for (int i = 0; i < 4; i++) {
        out[1 + i] = (uint8_t)(r->gap.count >> (8 * i));
        out[5 + i] = (uint8_t)(r->gap.bytes >> (8 * i));
    }
    for (int i = 0; i < 8; i++) {
        out[9 + i]  = (uint8_t)(r->gap.t_first >> (8 * i));
        out[17 + i] = (uint8_t)(r->gap.t_last >> (8 * i));
    }

    r->gap.count = 0U;
    r->gap.bytes = 0U;
    r->gap.t_first = 0U;
    r->gap.t_last = 0U;
    return true;
}