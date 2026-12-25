#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "$0")"
ROOT=$(pwd -P)

if [ ! -f "$ROOT/inputs/lineage-boot.img" ]; then
    echo "Error: inputs/lineage-boot.img not found."
    echo "Place your LineageOS 23.2 (begonia) base boot.img at inputs/lineage-boot.img and re-run ./build.sh."
    exit 1
fi

export B="$ROOT/out" AVB="$ROOT/tools/avbtool.py"
export ARCH=arm64 CROSS_COMPILE="${CROSS_COMPILE:-aarch64-linux-gnu-}" LOCALVERSION=-begonia-lab48
export KBUILD_BUILD_USER=begonia KBUILD_BUILD_HOST=lab
export TMPDIR="$ROOT/tmp" PYTHONDONTWRITEBYTECODE=1

mkdir -p "$B" "$TMPDIR" "$ROOT/package"
if [ ! -f "$B/.config" ] || ! cmp -s inputs/lab48.config "$B/.config"; then
    cp inputs/lab48.config "$B/.config"
    make -C linux O="$B" olddefconfig
fi

make -C linux O="$B" -j"${JOBS:-$(nproc)}" Image
(cd package && python3 "$ROOT/tools/package.py")
mv -f package/boot.img boot.img
sha256sum boot.img
echo "Done: $ROOT/boot.img"
