#!/usr/bin/env bash
# Installs the toolchain for, builds and flashes the firmware of a BIGTREETECH
# Manta M8P V2 (STM32H723) used as the mainboard MCU over USB. It runs on the
# host the board is connected to. The Anycubic boards are built by build.sh.
#
# This file may be distributed under the terms of the GNU GPLv3 license.

set -euo pipefail

cd "$(dirname "$0")"
# shellcheck source=scripts/flash-common.sh
. scripts/flash-common.sh

# Apart from .config and out/, which hold the host MCU or Anycubic build.
readonly CONFIG=.config.board-m8p
readonly OUT=out/m8p/
readonly SERIAL_BY_ID_DIR="${SERIAL_BY_ID_DIR:-/dev/serial/by-id}"
readonly SERIAL_GLOB='usb-Klipper_stm32h723xx_*'
readonly DFU_ID=0483:df11
readonly MAKE=(make "KCONFIG_CONFIG=$CONFIG" "OUT=$OUT")

usage() {
    cat <<USAGE
Usage: ./btt-m8p-v2.sh COMMAND [--no-bootloader] [--device DEVICE]

  install          install the ARM toolchain (apt, asks for sudo)
  build            write $CONFIG and build the firmware
  flash            build, stop Klipper, flash over USB, start Klipper
  all              install, then flash

  --no-bootloader  link for a board without a bootloader. On a board that
                   has BTT's SD card bootloader, this overwrites it.
  --device DEVICE  serial device or $DFU_ID; default: the one
                   $SERIAL_GLOB, else a board in DFU mode
USAGE
}

write_config() { # FLASH_START_SYMBOL
    cat > "$CONFIG" <<CFG
CONFIG_LOW_LEVEL_OPTIONS=y
CONFIG_MACH_STM32=y
CONFIG_MACH_STM32H723=y
$1=y
CONFIG_STM32_CLOCK_REF_25M=y
CONFIG_STM32_USB_PA11_PA12=y
CFG
}

build() { # FLASH_START_SYMBOL
    command -v arm-none-eabi-gcc > /dev/null \
        || die "arm-none-eabi-gcc not found; run ./btt-m8p-v2.sh install"
    write_config "$1"
    "${MAKE[@]}" olddefconfig
    "${MAKE[@]}" clean
    "${MAKE[@]}" "-j$(nproc)"
}

find_device() {
    local boards=()
    shopt -s nullglob
    # shellcheck disable=SC2206 # the glob part of the pattern must expand
    boards=("$SERIAL_BY_ID_DIR"/$SERIAL_GLOB)
    shopt -u nullglob
    if [[ ${#boards[@]} -eq 1 ]]; then
        echo "${boards[0]}"
    elif [[ ${#boards[@]} -gt 1 ]]; then
        die "several boards found, pick one with --device: ${boards[*]}"
    elif grep -q "$DFU_ID" <<< "$(lsusb)"; then
        echo "$DFU_ID"
    else
        die "no $SERIAL_GLOB in $SERIAL_BY_ID_DIR and no board in DFU mode." \
            "To enter DFU mode, hold BOOT, press RESET, release BOOT."
    fi
}

flash() { # DEVICE_OR_EMPTY
    local device="$1"
    refuse_while_printing
    [[ -n $device ]] || device="$(find_device)"
    stop_klipper_until_exit # it holds the serial port
    log "flashing $device"
    "${MAKE[@]}" flash "FLASH_DEVICE=$device"
}

report_flashed() {
    local version=unknown
    if [[ -f ${OUT}klipper.dict ]]; then
        version="$(python3 -c 'import json, sys
print(json.load(open(sys.argv[1]))["version"])' "${OUT}klipper.dict")"
    fi
    log "flashed version $version. Now power the printer off and on, then" \
        "check the mcu version. If it is still the old one, the board has no" \
        "bootloader: run this again with --no-bootloader."
}

command="${1:-}"
[[ $# -eq 0 ]] || shift
start_symbol=CONFIG_STM32_FLASH_START_20000
device=""
while [[ $# -gt 0 ]]; do
    case "$1" in
        --no-bootloader) start_symbol=CONFIG_STM32_FLASH_START_0000 ;;
        --device)
            [[ $# -ge 2 ]] || die "--device needs a value"
            device="$2"
            shift
            ;;
        *) usage >&2; die "unknown argument '$1'" ;;
    esac
    shift
done

case "$command" in
    install) ./install-mcu-build-toolchain.sh ;;
    build) build "$start_symbol" ;;
    flash)
        build "$start_symbol"
        flash "$device"
        report_flashed
        ;;
    all)
        ./install-mcu-build-toolchain.sh
        build "$start_symbol"
        flash "$device"
        report_flashed
        ;;
    -h | --help) usage ;;
    *) usage >&2; die "unknown command '$command'" ;;
esac
