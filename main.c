#include <stdio.h>
#include <string.h>
#include "blackbox.h"

/* Static AXI SRAM ring buffers matching calc.c (Section 5) */
static uint8_t imu_mem[65536];
static uint8_t can_mem[65536];
static uint8_t gps_mem[4096];
static uint8_t pwr_mem[4096];
static uint8_t eth_mem[131072];
static bb_ring_t rings[N_SRC];

/* Simple deterministic PRNG for repeatable trials */
static uint32_t rng_state = 0x12345678U;
static uint32_t rng_next(void)
{
    uint32_t x = rng_state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    rng_state = x;
    return x;
}

static void init_all_rings(void)
{
    ring_init(&rings[0], imu_mem, sizeof(imu_mem), REC_IMU);
    ring_init(&rings[1], can_mem, sizeof(can_mem), REC_CAN);
    ring_init(&rings[2], gps_mem, sizeof(gps_mem), REC_GPS);
    ring_init(&rings[3], pwr_mem, sizeof(pwr_mem), REC_PWR);
    ring_init(&rings[4], eth_mem, sizeof(eth_mem), REC_ETH);
}

/* Generate 1 ms of sensor records into the rings */
static void step_sources_1ms(uint32_t ms, uint64_t t_us, bool peak_can, uint32_t prod[N_SRC])
{
    static const uint8_t dummy[1024] = { 0xA5 };

    /* IMU: 1000 Hz (32 B) */
    if (ring_push(&rings[0], t_us, dummy, 32U)) { /* counted whether pushed or GAP */ }
    prod[0]++;

    /* CAN: 1500 Hz nominal (1 or 2/ms) or ~4500 Hz peak (4 or 5/ms) */
    uint32_t can_n = peak_can ? (4U + (ms & 1U)) : (1U + (ms & 1U));
    for (uint32_t c = 0U; c < can_n; c++) {
        ring_push(&rings[1], t_us + c * 150ULL, dummy, 10U);
        prod[1]++;
    }

    /* GPS: 10 Hz (80 B every 100 ms) */
    if ((ms % 100U) == 0U) {
        ring_push(&rings[2], t_us, dummy, 80U);
        prod[2]++;
    }

    /* Power/temp: 100 Hz (16 B every 10 ms) */
    if ((ms % 10U) == 0U) {
        ring_push(&rings[3], t_us, dummy, 16U);
        prod[3]++;
    }

    /* Camera UDP: ~122 Hz (1024 B every 8 ms, skipping every 41st tick) */
    if ((ms % 8U) == 0U && (ms % 328U) != 0U) {
        ring_push(&rings[4], t_us, dummy, 1024U);
        prod[4]++;
    }
}

/* Run one simulated logging session with optional eMMC stall and power cut */
static bool run_power_cut_trial(uint32_t run_ms, uint32_t stall_at, uint32_t stall_ms,
                                bool holdup_ok, bool peak_can)
{
    uint32_t prod[N_SRC] = { 0 };
    store_init();
    init_all_rings();
    store_boot(1U);

    uint64_t t_us = 1000ULL;
    for (uint32_t ms = 1U; ms <= run_ms; ms++) {
        t_us = (uint64_t)ms * 1000ULL;
        step_sources_1ms(ms, t_us, peak_can, prod);

        bool stalled = (stall_ms > 0U) && (ms >= stall_at) && (ms < (stall_at + stall_ms));
        if (!stalled) {
            store_pack(rings, t_us, (ms % 200U) == 0U);
        }
    }

    if (holdup_ok) {
        /* Hold-up capacitor keeps board alive until stall clears and flush finishes */
        t_us += (uint64_t)stall_ms * 1000ULL + 5000ULL;
        store_power_fail(rings, t_us, true);
    } else {
        /* Unwarned cut: simulate mid-block torn write and lose unwritten RAM tail */
        store_set_cut(0);
        store_pack(rings, t_us, true);
        store_power_fail(rings, t_us, false);
    }

    bb_stats_t st;
    report_scan(&st, false);

    if (st.missing_seq != 0U) {
        return false;
    }
    if (holdup_ok) {
        if (st.clean_stops != 1U) {
            return false;
        }
        for (uint32_t i = 0U; i < N_SRC; i++) {
            if ((st.rec_cnt[i] + st.gap_cnt[i]) != prod[i]) {
                return false;
            }
        }
    } else if (st.blocks_ok > 0U && st.unclean_stops == 0U) {
        return false;
    }
    return true;
}

/* Run the 1,054 verification trials from Section 7 */
static int run_all_tests(void)
{
    uint32_t fail_norm = 0U;
    uint32_t fail_stress = 0U;
    uint32_t fail_over = 0U;
    uint32_t fail_wrap = 0U;
    uint32_t fail_dmg = 0U;

    /* 1. 600 normal power cuts (stall up to 250 ms) */
    for (uint32_t i = 0U; i < 600U; i++) {
        uint32_t run_ms = 400U + (rng_next() % 800U);
        uint32_t stall_ms = rng_next() % 251U;
        uint32_t stall_at = (run_ms > stall_ms) ? (run_ms - stall_ms) : 1U;
        bool holdup = (i % 5U) != 0U;
        if (!run_power_cut_trial(run_ms, stall_at, stall_ms, holdup, false)) {
            fail_norm++;
        }
    }

    /* 2. 300 stressed power cuts (stall up to 900 ms, peak CAN) */
    for (uint32_t i = 0U; i < 300U; i++) {
        uint32_t run_ms = 1000U + (rng_next() % 800U);
        uint32_t stall_ms = 250U + (rng_next() % 651U);
        uint32_t stall_at = run_ms - stall_ms;
        bool holdup = (i % 3U) != 0U;
        if (!run_power_cut_trial(run_ms, stall_at, stall_ms, holdup, true)) {
            fail_stress++;
        }
    }

    /* 3. 150 overload trials (stall up to 1800 ms forcing GAP records) */
    for (uint32_t i = 0U; i < 150U; i++) {
        uint32_t stall_ms = 1100U + (rng_next() % 701U);
        if (!run_power_cut_trial(2200U, 300U, stall_ms, true, true)) {
            fail_over++;
        }
    }

    /* 4. Log wrap test: 4 full laps over the 128-block ring (>512 blocks) */
    {
        uint32_t prod[N_SRC] = { 0 };
        store_init();
        init_all_rings();
        store_boot(1U);
        for (uint32_t ms = 1U; ms <= 90000U; ms++) {
            uint64_t t_us = (uint64_t)ms * 1000ULL;
            step_sources_1ms(ms, t_us, false, prod);
            store_pack(rings, t_us, false);
        }
        store_power_fail(rings, 90001000ULL, true);
        bb_stats_t st;
        report_scan(&st, false);
        if (st.blocks_ok != LOG_BLOCKS || st.missing_seq != 0U || st.clean_stops != 1U) {
            fail_wrap++;
        }
    }

    /* 5a. Damage test 1: both checkpoints destroyed */
    {
        uint32_t prod[N_SRC] = { 0 };
        store_init();
        init_all_rings();
        store_boot(1U);
        for (uint32_t ms = 1U; ms <= 2500U; ms++) {
            step_sources_1ms(ms, (uint64_t)ms * 1000ULL, false, prod);
            store_pack(rings, (uint64_t)ms * 1000ULL, false);
        }
        store_power_fail(rings, 2501000ULL, true);
        store_corrupt_checkpoints();

        store_boot(2U);
        for (uint32_t ms = 2502U; ms <= 2800U; ms++) {
            step_sources_1ms(ms, (uint64_t)ms * 1000ULL, false, prod);
            store_pack(rings, (uint64_t)ms * 1000ULL, false);
        }
        store_power_fail(rings, 2801000ULL, true);

        bb_stats_t st;
        report_scan(&st, false);
        if (st.missing_seq != 0U || st.boots != 2U) {
            fail_dmg++;
        }
    }

    /* 5b. Damage test 2: single bit flip detected by CRC32 */
    {
        uint32_t prod[N_SRC] = { 0 };
        store_init();
        init_all_rings();
        store_boot(1U);
        for (uint32_t ms = 1U; ms <= 1000U; ms++) {
            step_sources_1ms(ms, (uint64_t)ms * 1000ULL, false, prod);
            store_pack(rings, (uint64_t)ms * 1000ULL, false);
        }
        store_power_fail(rings, 1001000ULL, true);
        store_flip_bit(1U, 64U); /* Corrupts seq 2 */

        bb_stats_t st;
        report_scan(&st, false);
        if (st.missing_seq != 1U) {
            fail_dmg++;
        }
    }

    /* 5c. Damage test 3: reboot after unclean stop sets PREV_UNCLEAN */
    {
        uint32_t prod[N_SRC] = { 0 };
        store_init();
        init_all_rings();
        store_boot(1U);
        for (uint32_t ms = 1U; ms <= 600U; ms++) {
            step_sources_1ms(ms, (uint64_t)ms * 1000ULL, false, prod);
            store_pack(rings, (uint64_t)ms * 1000ULL, false);
        }
        store_power_fail(rings, 601000ULL, false); /* Unclean stop */

        store_boot(2U);
        for (uint32_t ms = 602U; ms <= 1000U; ms++) {
            step_sources_1ms(ms, (uint64_t)ms * 1000ULL, false, prod);
            store_pack(rings, (uint64_t)ms * 1000ULL, false);
        }
        store_power_fail(rings, 1001000ULL, true);

        bb_stats_t st;
        report_scan(&st, false);
        if (st.boots != 2U || st.unclean_stops != 1U || st.clean_stops != 1U || st.missing_seq != 0U) {
            fail_dmg++;
        }
    }

    uint32_t total_fail = fail_norm + fail_stress + fail_over + fail_wrap + fail_dmg;
    printf("Power cuts, normal   (600): %u failed\n", (unsigned)fail_norm);
    printf("Power cuts, stressed (300): %u failed\n", (unsigned)fail_stress);
    printf("Overload stall       (150): %u failed\n", (unsigned)fail_over);
    printf("Log wrap, 4 laps       (1): %u failed\n", (unsigned)fail_wrap);
    printf("Damage & recovery      (3): %u failed\n", (unsigned)fail_dmg);
    printf("TOTAL (1054 trials)       : %u failed\n", (unsigned)total_fail);

    return (total_fail == 0U) ? 0 : 1;
}

/* Generate the sample stressed run report from Section 7 */
static int run_demo_report(void)
{
    uint32_t prod[N_SRC] = { 0 };
    store_init();
    init_all_rings();
    store_boot(1U);

    for (uint32_t ms = 1U; ms <= 3665U; ms++) {
        uint64_t t_us = (uint64_t)ms * 1000ULL;
        step_sources_1ms(ms, t_us, false, prod);

        /* Inject a 1.35 s stall starting at 1.85 s so Ethernet overflows at ~2.84 s */
        bool stalled = (ms >= 1850U) && (ms < 3200U);
        if (!stalled) {
            store_pack(rings, t_us, false);
        }
    }
    store_power_fail(rings, 3666000ULL, true);

    bb_stats_t st;
    report_scan(&st, true);
    return 0;
}

int main(int argc, char **argv)
{
    if (argc > 1 && strcmp(argv[1], "report") == 0) {
        return run_demo_report();
    }
    return run_all_tests();
}