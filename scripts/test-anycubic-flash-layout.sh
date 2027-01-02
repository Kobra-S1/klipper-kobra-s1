#!/bin/bash
# Checks that the Anycubic MCU changes apply only to Anycubic builds
# (CONFIG_WANT_FLASH_OTA): every other board gets upstream Klipper's defaults
# and commands (CONFIG_ANYCUBIC_K2P on the HC32F460), and the Kobra images
# match the flash layouts their bootloaders expect. An image linked or configured for another layout never
# starts, or erases its own code.
#
# Usage: scripts/test-anycubic-flash-layout.sh   (needs arm-none-eabi-gcc)
#
# This file may be distributed under the terms of the GNU GPLv3 license.

set -euo pipefail

cd "$(dirname "$0")/.."
export PATH="/usr/bin:$PATH"
work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT

fail() { echo "FAIL: $*" >&2; exit 1; }

build() { # NAME CONFIG_FILE - builds a copy of the config into $work/NAME
    local name="$1" cfg="$work/$1.config"
    cp "$2" "$cfg"
    make -s KCONFIG_CONFIG="$cfg" OUT="$work/$name/" olddefconfig > /dev/null
    make -s KCONFIG_CONFIG="$cfg" OUT="$work/$name/" -j"$(nproc)" \
        > "$work/$name.log" 2>&1 \
        || fail "$name build failed: $(grep -m3 -iE 'error' "$work/$name.log")"
}

check_commands() { # NAME anycubic|anycubic-upstream-cs1237|k2p|upstream
    python3 - "$work/$1/klipper.dict" "$1" "$2" <<'PY' || exit 1
import json, sys
path, name, want = sys.argv[1:]
commands = json.load(open(path))["commands"]
names = {c.split()[0] for c in commands}
anycubic = {"config_ota", "ota_start", "start_cs1237_report", "config_lis2dw12",
            "config_reset", "spi_set_software_bus", "i2c_set_software_bus"}
batched_adc = any(c.startswith("query_analog_in ") and "bytes_per_report" in c
                  for c in commands)
if want == "k2p":
    # No CS1237 load cell driver, STM32 reset helper or I2C driver on this MCU
    anycubic -= {"start_cs1237_report", "config_reset", "i2c_set_software_bus"}
    anycubic.add("bootloader_query_entery")
load_cell = {"query_cs1237", "cs1237_attach_trigger_analog", "trigger_analog_home",
             "trigger_analog_config_output"}
if want == "anycubic" and load_cell & names:
    sys.exit(f"FAIL: {name}: carries upstream's CS1237 driver")
if want == "anycubic-upstream-cs1237":
    # Upstream's CS1237 driver in place of Anycubic's
    anycubic -= {"start_cs1237_report"}
    anycubic |= load_cell
if want in ("anycubic", "k2p", "anycubic-upstream-cs1237"):
    if anycubic - names:
        sys.exit(f"FAIL: {name}: missing {sorted(anycubic - names)}")
    if batched_adc:
        sys.exit(f"FAIL: {name}: query_analog_in is not the Go-Klipper form")
else:
    if anycubic & names:
        sys.exit(f"FAIL: {name}: carries Anycubic commands "
                 f"{sorted(anycubic & names)}")
    if not batched_adc:
        sys.exit(f"FAIL: {name}: query_analog_in is not upstream's form")
PY
}

# A genuine STM32F103 runs at 72MHz at most and has no Anycubic bootloader.
plain="$work/plain.seed"
printf 'CONFIG_MACH_STM32=y\nCONFIG_MACH_STM32F103=y\n' > "$plain"
build plain "$plain"
for line in CONFIG_CLOCK_FREQ=72000000 CONFIG_WANT_ADXL345=y \
        CONFIG_WANT_BMI160=y CONFIG_WANT_NEOPIXEL=y; do
    grep -qx "$line" "$work/plain.config" || fail "plain STM32F103: no $line"
done
anycubic='^CONFIG_(WANT_FLASH_OTA|DEBUG|WANT_SENSOR_(CS1237|LIS2DW12))=y'
anycubic="$anycubic"'|^CONFIG_INITIAL_PINS="P|^CONFIG_FIRMWARE_VERSION='
if grep -E "$anycubic|^CONFIG_SERIAL_BAUD=576000" "$work/plain.config"; then
    fail "plain STM32F103: carries the Anycubic settings above"
fi
check_commands plain upstream
echo "PASS: a plain STM32F103 config keeps upstream's defaults and commands"

# One board per family the Anycubic code used to break.
for board in stm32f401 stm32f042 hc32f460-serial-PA3PA2; do
    build "$board" "test/configs/$board.config"
    check_commands "$board" upstream
    echo "PASS: $board builds with upstream's commands"
done

ks1="$work/ks1.seed"
printf 'CONFIG_MACH_STM32=y\nCONFIG_MACH_STM32F103=y\nCONFIG_WANT_FLASH_OTA=y\n' \
    > "$ks1"
build ks1 "$ks1"
for pair in CLOCK_FREQ:120000000 CLOCK_REF_FREQ:8000000 SERIAL_BAUD:576000 \
        FLASH_APPLICATION_ADDRESS:0x08008000 FLASH_APP1_ADDRESS:0x08008000 \
        FLASH_APP2_ADDRESS:0x08012000 FLASH_FACTORY_ADDRESS:0x0801C000 \
        FLASH_OTA_DATA_ADDRESS:0x0801E000; do
    sym="${pair%%:*}" want="${pair#*:}"
    got="$(sed -n "s/^#define CONFIG_$sym //p" "$work/ks1/autoconf.h")"
    [ -n "$got" ] && [ $((got)) -eq $((want)) ] \
        || fail "ks1: CONFIG_$sym is '${got:-unset}', the board needs $want"
done
grep -qx '#define CONFIG_INITIAL_PINS "PB4"' "$work/ks1/autoconf.h" \
    || fail "ks1: the startup pin PB4 is not set"
check_commands ks1 anycubic
# Upstream's [lis2dw] works next to Anycubic's [lis2dw12].
for cmd in config_lis2dw query_lis2dw query_lis2dw_status; do
    grep -q "\"$cmd oid=" "$work/ks1/klipper.dict" \
        || fail "ks1: no $cmd, a [lis2dw] section cannot be used"
done
echo "PASS: the Kobra S1 image has its flash layout and Anycubic commands"

upstream="$work/ks1-upstream.seed"
cat "$ks1" > "$upstream"
echo 'CONFIG_ANYCUBIC_CS1237_UPSTREAM=y' >> "$upstream"
build ks1-upstream "$upstream"
check_commands ks1-upstream anycubic-upstream-cs1237
echo "PASS: the Kobra S1 image can carry upstream's CS1237 driver instead"

k2p="$work/k2p.seed"
printf 'CONFIG_MACH_HC32F460=y\nCONFIG_ANYCUBIC_K2P=y\n' > "$k2p"
build k2p "$k2p"
for pair in CLOCK_FREQ:168000000 SERIAL_BAUD:576000 FLASH_SIZE:0xA000 \
        FLASH_APPLICATION_ADDRESS:0x8000 FLASH_APP1_ADDRESS:0x8000 \
        FLASH_APP2_ADDRESS:0x12000 FLASH_OTA_DATA_ADDRESS:0x3E000 \
        FLASH_SECTOR_SIZE:0x2000; do
    sym="${pair%%:*}" want="${pair#*:}"
    got="$(sed -n "s/^#define CONFIG_$sym //p" "$work/k2p/autoconf.h")"
    [ -n "$got" ] && [ $((got)) -eq $((want)) ] \
        || fail "k2p: CONFIG_$sym is '${got:-unset}', the board needs $want"
done
grep -q '"RESERVE_PINS_serial": *"PB7,PB6"' "$work/k2p/klipper.dict" \
    || fail "k2p: the host serial port is not PB7/PB6"
check_commands k2p k2p
echo "PASS: the Kobra 2 Pro image has its flash layout and Anycubic commands"

# build.sh itself, on a copy of the tree: it writes into out/ and the tree root.
mkdir "$work/tree"
# ci_build and ci_cache hold CI's toolchains, with directories rm cannot empty.
tar -cf - --exclude=./.git --exclude=./out --exclude='./.config*' \
    --exclude=./ci_build --exclude=./ci_cache . | tar -xf - -C "$work/tree"
printf 'keep me\n' > "$work/tree/.config.ks1"
(cd "$work/tree" && ./build.sh --board ks1) > "$work/buildsh.log" 2>&1 \
    || fail "build.sh --board ks1 failed: $(tail -5 "$work/buildsh.log")"
grep -q 'payload size OK: [0-9]*/40960 bytes' "$work/buildsh.log" \
    || fail "build.sh did not derive the 40960-byte OTA limit"
grep -q 'app at 0x08008000' "$work/buildsh.log" \
    || fail "build.sh did not check the vector table"
[ "$(cat "$work/tree/.config.ks1")" = "keep me" ] \
    || fail "build.sh --board overwrote a hand-kept .config.ks1"
ls "$work"/tree/out/firmware_v*_*.bin > /dev/null \
    || fail "build.sh produced no firmware_v*.bin"
echo "PASS: build.sh --board ks1 builds a checked image"

(cd "$work/tree" && rm -f out/firmware_v* \
        && ./build.sh --board ks1 --cs1237 upstream) \
    > "$work/buildsh-upstream.log" 2>&1 \
    || fail "build.sh --cs1237 upstream failed: $(tail -5 "$work/buildsh-upstream.log")"
ls "$work"/tree/out/firmware_v*_cs1237-upstream.bin > /dev/null \
    || fail "build.sh did not mark the upstream CS1237 image in its file name"
echo "PASS: build.sh --cs1237 upstream builds a marked image"

(cd "$work/tree" && rm -f out/firmware_v* && ./build.sh --board k2p) \
    > "$work/buildsh-k2p.log" 2>&1 \
    || fail "build.sh --board k2p failed: $(tail -5 "$work/buildsh-k2p.log")"
grep -q 'payload size OK: [0-9]*/40951 bytes' "$work/buildsh-k2p.log" \
    || fail "build.sh did not keep the whole K2P file inside 40 KiB"
grep -q 'app at 0x00008000' "$work/buildsh-k2p.log" \
    || fail "build.sh did not check the K2P vector table"
echo "PASS: build.sh --board k2p builds a checked image"
