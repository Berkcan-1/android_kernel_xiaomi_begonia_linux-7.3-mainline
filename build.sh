#!/usr/bin/env bash
# Standalone build script for Xiaomi Redmi Note 8 Pro (begonia / MT6785)
# Mainline Linux 7.3.10 Kernel (Clang ThinLTO or GCC)
#
# Usage:
#   ./build.sh                                    # Clang ThinLTO (set CLANG_BIN if not in PATH)
#   CLANG_BIN=/path/to/clang/bin ./build.sh       # Custom Clang toolchain path
#   USE_CLANG_LTO=0 ./build.sh                    # Build with GCC (aarch64-linux-gnu-)
#   JOBS=8 ./build.sh                             # Limit parallel jobs
set -euo pipefail

REPO_DIR=$(cd -- "$(dirname -- "$0")" && pwd -P)
OUT_DIR="${OUT_DIR:-$REPO_DIR/out}"
USE_CLANG_LTO="${USE_CLANG_LTO:-1}"
JOBS="${JOBS:-$(nproc)}"
DEFCONFIG="${DEFCONFIG:-begonia_defconfig}"

export ARCH=arm64
export LOCALVERSION="${LOCALVERSION:--begonia-pm54-nf1}"
export KBUILD_BUILD_USER="${KBUILD_BUILD_USER:-begonia}"
export KBUILD_BUILD_HOST="${KBUILD_BUILD_HOST:-nf1}"
export PYTHONDONTWRITEBYTECODE=1

MAKE_EXTRA=()
if [ "$USE_CLANG_LTO" = "1" ]; then
    if [ -n "${CLANG_BIN:-}" ]; then
        export PATH="$CLANG_BIN:$PATH"
    fi
    if ! command -v clang >/dev/null 2>&1; then
        echo "ERROR: clang not found in PATH. Set CLANG_BIN=/path/to/clang/bin or USE_CLANG_LTO=0." >&2
        exit 1
    fi
    MAKE_EXTRA+=(LLVM=1 LLVM_IAS=1 CC=clang LD=ld.lld AR=llvm-ar NM=llvm-nm OBJCOPY=llvm-objcopy OBJDUMP=llvm-objdump STRIP=llvm-strip)
    MAKE_EXTRA+=(KCFLAGS="-mtune=cortex-a76 -Wno-unknown-warning-option")
else
    export CROSS_COMPILE="${CROSS_COMPILE:-aarch64-linux-gnu-}"
    MAKE_EXTRA+=(KCFLAGS="-mtune=cortex-a76.cortex-a55")
fi

mkdir -p "$OUT_DIR"

echo "==> Configuring ($DEFCONFIG, LTO=$USE_CLANG_LTO, OUT=$OUT_DIR)"
make -C "$REPO_DIR" O="$OUT_DIR" "${MAKE_EXTRA[@]}" "$DEFCONFIG"

echo "==> Building ARM64 Image with -j$JOBS"
make -C "$REPO_DIR" O="$OUT_DIR" "${MAKE_EXTRA[@]}" -j"$JOBS" Image

echo "==> Wrapping Image with MediaTek LK entry stub -> $OUT_DIR/Image.lk.gz"
python3 "$REPO_DIR/tools/mk_image_lk.py" \
    --input "$OUT_DIR/arch/arm64/boot/Image" \
    --output "$OUT_DIR/Image.lk.gz"

echo ""
echo "Build complete:"
ls -lh "$OUT_DIR/arch/arm64/boot/Image" "$OUT_DIR/Image.lk.gz"
