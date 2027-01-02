# Mainline Linux 7.3.10 Kernel for Xiaomi Redmi Note 8 Pro (`begonia` / MT6785)

A custom **Mainline Linux 7.3.10** kernel tree brought up from legacy **4.14** for the **Xiaomi Redmi Note 8 Pro (`begonia`, MediaTek Helio G90T / MT6785)**, tuned for **AOSP 16** performance, smoothness, thermal stability, and standby battery life.

> **Status:** Boots AOSP 16 (`user`, SELinux `Enforcing`) with **Clang 20 + ThinLTO** (`7.3.10-begonia-pm54-nf1`).

---

## Highlights & Optimizations

### Scheduler & Responsiveness
- **EEVDF** scheduler (default in Linux 7.3) with `CONFIG_SCHED_CACHE=y` (cache-aware LLC load balancing) and `CONFIG_SCHED_CLUSTER=y`.
- **EAS + `schedutil`** with MT6785 Cortex-A55 (`cpu0–5`, scale `420`) / Cortex-A76 (`cpu6–7`, scale `1024`) energy model and `100 µs` transition latency (`drivers/soc/mediatek/begonia-cpufreq.c`).
- **`PREEMPT_DYNAMIC`** (`preempt=full`), **Core Scheduling** (`CONFIG_SCHED_CORE=y`), **20-bucket `uclamp`** (`CONFIG_UCLAMP_BUCKETS_COUNT=20`), and **PSI** (`CONFIG_PSI=y`).
- **Thermal Pressure Tracking:** `begonia-cpufreq.c` reports thermal/battery-saver caps to the scheduler via `arch_update_hw_pressure()`.
- **Touch IRQ Affinity:** `begonia-nvt.c` pins the Novatek NT36672A EINT1 threaded IRQ to the Cortex-A76 big cores (`cpu6–7`) via `irq_set_affinity_and_hint()`.

### Memory Management & ART
- **MGLRU** (`CONFIG_LRU_GEN_ENABLED=y`, `CONFIG_LRU_GEN_STATS=y`), **Maple Tree VMAs**, and **Per-VMA Locks** (`CONFIG_PER_VMA_LOCK=y`).
- **`userfaultfd`** (`CONFIG_USERFAULTFD=y`) for Android 16 ART Concurrent Mark-Compact (CMC) GC.
- **Multi-Size THP (`mTHP`)** in `madvise` mode (`CONFIG_TRANSPARENT_HUGEPAGE_MADVISE=y`).
- **ZRAM Multi-Compression** (`CONFIG_ZRAM_MULTI_COMP=y`, `lz4` primary + `zstd` recompression) with writeback & memory tracking.
- **KSM** (`CONFIG_KSM=y`), **DAMON** proactive reclaim & LRU sort (`CONFIG_DAMON_RECLAIM=y`, `CONFIG_DAMON_LRU_SORT=y`), **`ANON_VMA_NAME`**, **`SECRETMEM`**, and **`CMA` / DMA-BUF CMA heap** (`CONFIG_CMA_SIZE_MBYTES=0`).

### Storage, I/O & Filesystems
- **`io_uring`**, **F2FS** with Unicode casefolding & transparent compression (`LZ4`/`LZ4HC`/`ZSTD`), **EROFS** (`LZ4`/`LZMA`/`ZSTD`).
- **FUSE Passthrough** (`CONFIG_FUSE_PASSTHROUGH=y`) for near-native Android Scoped Storage I/O.
- **BLK-MQ schedulers:** `kyber` (default for UFS 2.1), `bfq`, `mq-deadline`, plus **`iocost`**, **`iolatency`**, and **Writeback Throttling (`CONFIG_BLK_WBT_MQ=y`)**.
- **Inline Encryption (`fscrypt`)** and **OverlayFS**.

### Power Management & Thermals
- **Power-Efficient Workqueues** (`CONFIG_WQ_POWER_EFFICIENT_DEFAULT=y`) and **RCU Lazy Callbacks** (`CONFIG_RCU_NOCB_CPU_DEFAULT_ALL=y`, `CONFIG_RCU_LAZY=y`).
- **PowerCap / DTPM** (`CONFIG_DTPM_CPU=y`) and **Power Allocator (IPA)** thermal governor (`CONFIG_THERMAL_GOV_POWER_ALLOCATOR=y`).
- **Stepped LVTS Thermal Trips:** `begonia-lvts.c` adds smooth passive trip points at `60°C`, `68°C`, and `76°C` (`4°C` hysteresis) before the `85°C` critical trip.
- **Custom MT6785 Sleep Path:** `begonia-sleep.c` and `begonia-spm.c` retain WFI without cpuidle tick freeze for reliable `alarmtimer` wakeups under LK handoff.

### Networking, Compiler & Overhead Cleanup
- **Clang ThinLTO** (`CONFIG_LTO_CLANG_THIN=y`, `LLVM=1`, `-mtune=cortex-a76`).
- **eBPF JIT Always-On**, **TCP BBR** default, **`fq_codel`** default + **`CAKE`**, **Netfilter Flow Table offload**, and in-kernel **WireGuard**.
- **Production Overhead Cleanup:** `KASAN`, `DEBUG_INFO`, `LOCKDEP`, `PROVE_LOCKING`, `SLUB_DEBUG`, `DEBUG_PREEMPT`, `SCHED_DEBUG`, and `SHRINKER_DEBUG` disabled while keeping Perfetto hooks (`PERF_EVENTS`, `TRACEPOINTS`, `FTRACE`).

---

## Repository Layout

| Path | Description |
| --- | --- |
| `arch/arm64/configs/begonia_defconfig` | Resolved production defconfig used for AOSP 16 (`7.3.10-begonia-pm54-nf1`) |
| `configs/begonia_lab48_defconfig` | Base Lab 48 / PM54 defconfig |
| `configs/begonia_newfeatures.fragment` | Kconfig optimization fragment applied on top of `begonia_lab48_defconfig` |
| `patches/begonia_kernel_perf.patch` | Standalone reference copy of the C patches already applied to `begonia-{cpufreq,lvts,nvt}.c` |
| `tools/mk_image_lk.py` | Wraps `arch/arm64/boot/Image` with the MediaTek LK `0x180000` entry stub and gzips it to `Image.lk.gz` |
| `prebuilt/fstab.mt6785` | Mainline `/dev/block/by-name/` compatible `fstab` for MT6785 |
| `build.sh` | Standalone build script (Clang ThinLTO or GCC) |

---

## Building

### Requirements
- Linux x86_64 host with `make`, `python3`, `bc`, `bison`, `flex`, `libssl-dev`, `libelf-dev`
- **Recommended:** Android Clang (`r547379` / Clang 20+ with `lld` and `llvm-*` tools)
- **Alternative:** `gcc-aarch64-linux-gnu`

### Build with Clang ThinLTO (Default)
```bash
CLANG_BIN=/path/to/clang-r547379/bin JOBS=$(nproc) ./build.sh
```

### Build with GCC
```bash
USE_CLANG_LTO=0 CROSS_COMPILE=aarch64-linux-gnu- JOBS=$(nproc) ./build.sh
```

The output images are written to:
- `out/arch/arm64/boot/Image` (raw ARM64 kernel)
- `out/Image.lk.gz` (MediaTek LK-wrapped gzipped kernel for AOSP `boot.img`)

---

## Recommended Kernel Command Line (AOSP 16 `boot.img` v2)

```text
bootopt=64S3,32N2,64N2
androidboot.init_fatal_reboot_target=recovery
androidboot.serialconsole=0
androidboot.hardware=mt6785
androidboot.product.hardware.sku=begonia
clk_ignore_unused
fw_devlink=off
rt_group_sched=0
preempt=full
rcu_nocbs=all
rcutree.enable_rcu_lazy=1
psi=1
transparent_hugepage=madvise
```

> **Note:** `rt_group_sched=0` is required on Android so global RT budgets apply to Bluetooth/audio `SCHED_FIFO` threads.

---

## Hardware & Toolchain Notes
- **ARMv8.2-A:** MediaTek Helio G90T (Cortex-A76/A55) does not implement ARMv8.3 PAC or ARMv8.5 BTI in hardware; both are intentionally disabled.
- **`sched_ext` & Rust:** Disabled in the default config when building without `pahole >= 1.21` (BTF) or `rustc >= 1.85` / `bindgen >= 0.71`.
- **UFS 2.1:** Begonia uses UFS 2.1 hardware; runtime PM and Hibern8 are active in `drivers/ufs/host/ufs-mt6785.c`.

---

## License

This kernel tree is licensed under the **GNU General Public License v2.0** (`GPL-2.0`). See [`COPYING`](COPYING) for details.
