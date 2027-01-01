#!/bin/bash
# Runs the MCU OTA code (src/otacmd.c, src/ota_data.c and the board's files)
# natively against a flash model, for the Kobra S1 and the Kobra 2 Pro, and
# checks that mcu_ota_flasher.py refuses the other board's image.
#
# Usage: scripts/test-anycubic-ota.sh   (needs gcc; PYTHON needs pyserial)
#
# This file may be distributed under the terms of the GNU GPLv3 license.

set -euo pipefail

cd "$(dirname "$0")/.."
work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT

run() { # BOARD EXTRA_CFLAG SEED_LINE...
    local board="$1" cflag="$2" dir="$work/$1"
    shift 2
    mkdir -p "$dir/src/board" "$dir/src/generic" "$dir/src/stm32" "$dir/out"
    printf '%s\n' "$@" > "$dir/seed"
    make -s KCONFIG_CONFIG="$dir/seed" OUT="$dir/out/" olddefconfig > /dev/null
    make -s KCONFIG_CONFIG="$dir/seed" OUT="$dir/out/" "$dir/out/autoconf.h" \
        > /dev/null
    cp "$dir/out/autoconf.h" src/otacmd.c src/ota_data.c src/ota_data.h \
        test/anycubic_ota/sim.h test/anycubic_ota/ota_test.c "$dir/src/"
    local header
    for header in command.h sched.h basecmd.h hc32f460_efm.h board/irq.h \
            board/misc.h board/gpio.h board/internal.h \
            board/Debug_serial_irq.h generic/armcm_timer.h; do
        printf '#include "sim.h"\n' > "$dir/src/$header"
    done
    cp src/stm32/flash.h "$dir/src/stm32/flash.h"
    local sources=(otacmd.c ota_data.c ota_test.c)
    if [[ "$board" == k2p ]]; then
        cp src/hc32f460/{flash.c,flash.h,ota_k2p.c,ota_k2p.h} "$dir/src/board/"
        sources+=(board/flash.c board/ota_k2p.c)
    else
        cp src/stm32/flash.h "$dir/src/board/flash.h"
    fi
    (cd "$dir/src" && gcc -std=gnu11 -O1 -w "$cflag" -I. "${sources[@]}" \
        -o ../test)
    "$dir/test" || { echo "FAIL: $board OTA" >&2; exit 1; }
    echo "PASS: $board OTA"
}

run ks1 -DSIM_KS1 CONFIG_MACH_STM32=y CONFIG_MACH_STM32F103=y \
    CONFIG_WANT_FLASH_OTA=y
run k2p -DSIM_K2P CONFIG_MACH_HC32F460=y CONFIG_ANYCUBIC_K2P=y

"${PYTHON:-python3}" -B - <<'PY'
import struct

from mcu_ota_flasher import check_image_matches_mcu

def image(reset):
    return struct.pack("<II", 0x20000000, reset) + bytes(64)

k2p, ks1 = image(0x000080e9), image(0x0800ceb5)
for mcu, fw, ok in [("HC32F460", k2p, True), ("HC32F460", ks1, False),
                    ("stm32f103xe", ks1, True), ("stm32f103xe", k2p, False)]:
    try:
        check_image_matches_mcu(fw, mcu)
        assert ok, "FAIL: flasher accepts a foreign image for " + mcu
    except ValueError:
        assert not ok, "FAIL: flasher refuses the right image for " + mcu
print("PASS: flasher refuses the other board's image")
PY
