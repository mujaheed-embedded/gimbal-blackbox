# Gimbal Black Box — Data Logger Design

Architecture document and C reference model for a ruggedized 24-hour gimbal black-box data logger based on an **STM32H743** microcontroller and soldered **pSLC eMMC** storage.

* **Full Design Document:** [`Gimbal_BlackBox_Design.pdf`](./Gimbal_BlackBox_Design.pdf)

## Repository Structure

| File | Description |
| :--- | :--- |
| `Gimbal_BlackBox_Design.pdf` | 8-page hardware, firmware, power-cut, and verification design document[cite: 1, 8] |
| `calc.c` | Data budget, AXI SRAM ring sizing, stall tolerance, and hold-up capacitor calculator[cite: 1, 2, 4, 7] |
| `blackbox.h` | Shared constants, 32-byte `BOX3` block header, 8-byte record header, and 25-byte `GAP` definitions[cite: 5, 6] |
| `ring.c` | Single-producer/single-consumer lock-free ring buffers and non-blocking `GAP` counters[cite: 3, 4] |
| `store.c` | 32 KB block packer, IEEE CRC32 integrity check, raw eMMC ring simulator, A/B checkpoints, and recovery[cite: 4, 5, 6] |
| `report.c` | Minimal PC log reader (`blackbox report`) verifying block CRCs, sequence continuity, and `GAP` records[cite: 5, 6] |
| `main.c` | 1,054-trial test harness (`blackbox test`) covering power cuts, eMMC stalls, log wrap, and corruption recovery |
| `Makefile` | Build targets with `-Wall -Wextra -Wpedantic` and `-fsanitize=address,undefined` |

## Build & Run

Compile both `blackbox` (with ASan + UBSan) and `calc`:

```bash
make