# Linux 7.3.10 Kernel for Xiaomi Redmi Note 8 Pro (`begonia`)

A mainline-based **Linux 7.3.10** kernel port for the **Xiaomi Redmi Note 8 Pro (`begonia`, MediaTek Helio G90T / MT6785)** running **LineageOS 23.2 (Android 16)**, upgraded from the stock 4.14 vendor kernel.

## Highlights

- **Linux 7.3.10 Core Features:**
  - **EEVDF** CPU scheduler (`CONFIG_PREEMPT=y`, `CONFIG_NO_HZ_IDLE=y`)
  - **MGLRU** Multi-Generational LRU (`CONFIG_LRU_GEN=y`, `CONFIG_LRU_GEN_ENABLED=y`)
  - **Per-VMA Locks & Maple Tree** (`CONFIG_PER_VMA_LOCK=y`)
  - **Kyber** I/O scheduler support (`CONFIG_MQ_IOSCHED_KYBER=y`)
- **Zero-Copy Display & Hardware VSYNC (`begonia-disp.c`):**
  - Direct **Zero-Copy M4U AFBC** scanout on `DISP_OVL0` (eliminates 10.4 MB/frame CPU copy)
  - Real hardware **`DISP_RDMA0` (`FRAME_START`, GIC SPI 252)** 60.00 Hz VSYNC
  - Hardware-VSYNC-locked `present_fence` and `release_fence` signaling for tear-free 60 FPS scrolling (`Launcher3` median frame time **6 ms**, 99th percentile **29 ms**, **3.07%** jank, GPU **2–5 ms**)
- **Hardware-Interrupt Touchscreen (`begonia-nvt.c`):**
  - Novatek NT36672A SPI driver upgraded to **hardware `EINT1` (`GPIO1`) rising-edge IRQ** with high-speed SPI and automatic fallback/resume re-arm
- **GPU & CPU Scaling:**
  - Mali-G76 MC4 (`begonia-mfg.c`) running at **728 MHz**
  - Glitchless `schedutil` CPUFreq (`begonia-cpufreq.c`) with 200 µs transition latency
- **Safe Reboot / Power-Off (`begonia-pwrap.c`):**
  - Audited MT6359 RTC / MT6785 RGU WDT reboot & shutdown sequence (clears `DDR_RESERVE`, prevents LK `veritymode=eio` display panic)

## Hardware Status

| Subsystem | Status | Notes |
|---|---|---|
| Display (1080×2340 @ 60 Hz) | Working | Zero-Copy M4U AFBC + hardware RDMA0 VSYNC |
| Touchscreen (CSOT NT36672A) | Working | Hardware `EINT1` IRQ + fast SPI |
| GPU (Mali-G76 MC4) | Working | 728 MHz, 2–5 ms frame times |
| Wi-Fi (CONNSYS Gen4m) | Working | Built-in `wlan_6785_axi` |
| Bluetooth & Audio | Working | BTIF DMA + audio |
| Modem / Calls / Mobile Data | Working | CCCI / CCIF |
| Battery / Charging / Thermals | Working | MT6359 PMIC + LVTS thermal, 0 idle wakelocks |
| Flashlight & Sensors | Working | Torch + SCP sensors |
| Reboot / Power-Off / Recovery | Working | Clean WDT + RTC handling |
| Camera | Partial (WIP) | All 5 sensors, I2C2/4/7, MCLK, SENINF, Pass 1 (`CAM_A/C` + `CAMSV`), M4U, and `/dev/mtk_cmdq` work; Pass 2 (`DIP` `CMDQ_EVENT_DIP_CQ_THREAD0_EOF`) still times out |
| Fingerprint | Not tested / Skipped | Out of scope for this port |

## Build Prerequisites

On Ubuntu / Debian:

```bash
sudo apt update
sudo apt install -y gcc-aarch64-linux-gnu bc bison flex libssl-dev make python3
```

You also need a base **LineageOS 23.2 (`begonia`)** `boot.img` (used only to extract the ramdisk, DTB, and AVB header/signing layout). Place it at:

```text
inputs/lineage-boot.img
```

## Building

```bash
chmod +x build.sh
./build.sh
```

By default, `build.sh` compiles `linux/` out-of-tree into `out/` using `inputs/lab48.config` and packages an AVB-verified `boot.img` in the repository root.

You can override parallelism or toolchain prefix if needed:

```bash
JOBS=16 CROSS_COMPILE=aarch64-linux-gnu- ./build.sh
```

## Flashing

> **Warning:** Back up your current `boot.img` (and `seccfg`) before flashing. Always keep a known-good stock `boot.img` handy.

```bash
adb reboot bootloader
fastboot flash boot boot.img
fastboot reboot
```

## Repository Layout

- `linux/` — Linux 7.3.10 kernel source tree with MT6785 (`begonia`) platform drivers under `drivers/soc/mediatek/`
- `inputs/lab48.config` — Tested ARM64 kernel configuration for `begonia`
- `tools/` — Boot image unpack/repack and AVB signing scripts (`package.py`, `avbtool.py`, `unpack_bootimg.py`) plus NT36672A touch firmware
- `build.sh` — Reproducible out-of-tree kernel build and `boot.img` packager

## License

The Linux kernel source in `linux/` is licensed under **GPL-2.0-only** (see `linux/COPYING`).
