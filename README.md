cat << 'EOF' > README.md
# Gimbal Black Box — Data Logger Design

Architecture document and C reference model for a ruggedized 24-hour gimbal black-box data logger based on an **STM32H743** microcontroller and soldered **pSLC eMMC** storage.

* **Full Design Document:** [`Gimbal_BlackBox_Design.pdf`](./Gimbal_BlackBox_Design.pdf)

## Repository Structure

| File | Description |
| :--- | :--- |
| `Gimbal_BlackBox_Design.pdf` | 8-page hardware, firmware, power-cut, and verification design document |
| `calc.c` | Data budget, AXI SRAM ring sizing, stall tolerance, and hold-up capacitor calculator |
| `blackbox.h` | Shared constants, 32-byte `BOX3` block header, 8-byte record header, and 25-byte `GAP` definitions |
| `ring.c` | Single-producer/single-consumer lock-free ring buffers and non-blocking `GAP` counters |
| `store.c` | 32 KB block packer, IEEE CRC32 integrity check, raw eMMC ring simulator, A/B checkpoints, and recovery |
| `report.c` | Minimal PC log reader (`blackbox report`) verifying block CRCs, sequence continuity, and `GAP` records |
| `main.c` | 1,054-trial test harness (`blackbox test`) covering power cuts, eMMC stalls, log wrap, and corruption recovery |
| `Makefile` | Build targets with `-Wall -Wextra -Wpedantic` and `-fsanitize=address,undefined` |

## Build & Run

Compile both `blackbox` (with ASan + UBSan) and `calc`:

```bash
make