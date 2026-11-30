#include <stdio.h>

#define N 5

int main(void)
{
    /* Source names, nominal rates (Hz), payload sizes (B), and chosen ring sizes (B) */
    const char *nm[N] = {"IMU", "CAN", "GPS", "PWR", "ETH"};
    const double r[N] = {1000, 1500, 10, 100, 1e6 / 8 / 1024};
    const double p[N] = {32, 10, 80, 16, 1024};
    const double ch[N] = {65536, 65536, 4096, 4096, 131072};

    /* 8 B record header, max CAN bus rate, 0.6 s hold target, 32 KB block size */
    const double H = 8, fps = 500e3 / 111, cv = 0.6, bl = 32768;
    double nom[N], pk[N], tn = 0, tp = 0, rg = 0;

    /* Compute nominal byte rates, peak byte rates, and total ring RAM */
    for (int i = 0; i < N; i++) {
        nom[i] = r[i] * (p[i] + H);
        pk[i] = nom[i];
        rg += ch[i];
    }
    pk[1] = fps * (p[1] + H); /* Worst-case 100% loaded CAN bus */

    for (int i = 0; i < N; i++) {
        tn += nom[i];
        tp += pk[i];
    }

    /* Minimum ring buffer size: 0.6 s at peak rate plus burst headroom */
    double bu = 4e6 / 8 / 1024 * (1024 + H); /* 4 Mbps camera burst */
    double ne[N];
    for (int i = 0; i < N; i++) {
        ne[i] = pk[i] * cv;
    }
    ne[2] += 1024 + 13 * H;        /* GPS 1 KB NMEA burst headroom */
    ne[4] += (bu - pk[4]) * 0.1;   /* 100 ms Ethernet burst headroom */

    /* Print per-source data budget and ring hold times */
    printf("%-4s %10s %10s %10s %8s %8s\n", "src", "nominal", "peak", "min ring", "chosen", "hold s");
    for (int i = 0; i < N; i++) {
        printf("%-4s %10.0f %10.0f %10.0f %8.0f %8.2f\n", nm[i], nom[i], pk[i], ne[i], ch[i], ch[i] / pk[i]);
    }

    /* Print daily storage, AXI SRAM usage, eMMC stall tolerance, and block fill rate */
    printf("total nominal %.0f B/s = %.2f GB/day\ntotal worst   %.0f B/s = %.2f GB/day\n",
           tn, tn * 86400 / 1e9, tp, tp * 86400 / 1e9);
    printf("rings %.0f KB, blocks %.0f KB, total %.0f KB (%.0f%% of 512 KB)\n",
           rg / 1024, 4 * bl / 1024, (rg + 4 * bl) / 1024, (rg + 4 * bl) / 524288 * 100);
    printf("stall tolerated: worst %.2f s, nominal %.2f s\n",
           (rg + 3 * bl) / tp, (rg + 3 * bl) / tn);
    printf("block fills in %.0f ms (%.1f blocks/s)\n",
           bl / tn * 1000, tn / bl);

    /* Power-fail hold-up energy (1.5 W for 0.6 s at 85% efficiency) and capacitance (16 V to 8 V) */
    double E = 1.5 * 0.6 / 0.85;
    double c = 2 * E / (16 * 16 - 8 * 8);
    printf("hold-up energy %.2f J, capacitance %.1f mF, with 60%% derating %.1f mF\n",
           E, c * 1e3, c / 0.6 * 1e3);

    return 0;
}