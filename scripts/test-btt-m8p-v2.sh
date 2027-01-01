#!/usr/bin/env bash
# Tests btt-m8p-v2.sh: the Kconfig it writes, and what it does to the running
# printer while flashing. Kconfig is evaluated for real; the compiler, the
# flasher, the services and the USB devices are stubs that record their calls.
#
# Usage: scripts/test-btt-m8p-v2.sh
#
# This file may be distributed under the terms of the GNU GPLv3 license.

set -euo pipefail

repo="$(cd "$(dirname "$0")/.." && pwd)"
work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT
tree="$work/tree"
bin="$work/bin"
serial="$work/by-id"
calls="$work/calls"
output="$work/output"
real_make="$(command -v make)"

mkdir -p "$tree/lib" "$bin"
cp -r "$repo/Makefile" "$repo/src" "$repo/scripts" "$tree/"
cp -r "$repo/lib/kconfiglib" "$tree/lib/"
cp "$repo/btt-m8p-v2.sh" "$tree/"

stub() { # NAME BODY
    printf '#!/usr/bin/env bash\n%s\n' "$2" > "$bin/$1"
    chmod +x "$bin/$1"
}
stub make "case \"\$*\" in
  *olddefconfig*) exec '$real_make' \"\$@\" ;;
esac
echo \"make \$*\" >> '$calls'
if [[ -n \${STUB_LEAVE_ERROR:-} && \"\$*\" == *flash* ]]; then
  # What dfu-util prints on a real H723 when the write worked and the board
  # restarted before it could answer.
  echo 'File downloaded successfully'
  echo 'dfu-util: Error during download get_status'
  exit 1
fi
case \"\$*\" in
  *FLASH_DEVICE=0483:df11) exit \"\${STUB_FLASH_EXIT:-0}\" ;;
  *flash*)
    # Like a real board: asked over serial, it drops into DFU mode too late
    # for the flasher, which then finds nothing to write to.
    if [[ -n \${STUB_LATE_DFU:-} ]]; then
      echo 'ID 0483:df11' > '$work/dfu'
      exit 1
    fi
    exit \"\${STUB_FLASH_EXIT:-0}\" ;;
esac"
stub sudo 'exec "$@"'
stub systemctl "case \"\$1\" in
  is-active) exit \"\${STUB_KLIPPER_INACTIVE:-0}\" ;;
  *) echo \"systemctl \$*\" >> '$calls' ;;
esac"
# shellcheck disable=SC2016 # the stub expands this when it runs
stub curl 'echo "{\"result\": {\"status\": {\"print_stats\": {\"state\": \"${STUB_PRINT_STATE:-standby}\"}}}}"'
# shellcheck disable=SC2016 # the stub expands this when it runs
stub lsusb "cat '$work/dfu' 2> /dev/null; echo \"\${STUB_LSUSB:-}\""
stub sleep ':'
stub arm-none-eabi-gcc 'exit 0'
printf '#!/usr/bin/env bash\necho install >> "%s"\n' "$calls" \
    > "$tree/install-mcu-build-toolchain.sh"
chmod +x "$tree/install-mcu-build-toolchain.sh"

fail() {
    echo "FAIL: $*" >&2
    sed 's/^/  output: /' "$output" >&2
    sed 's/^/  call: /' "$calls" >&2
    exit 1
}

boards() { # NAME... - the serial devices that are plugged in
    rm -rf "$serial"
    mkdir -p "$serial"
    local name
    for name in "$@"; do touch "$serial/$name"; done
}

run() { # ARGS... - runs the script; sets $status
    : > "$calls"
    rm -f "$work/dfu"
    status=0
    PATH="$bin:$PATH" SERIAL_BY_ID_DIR="$serial" "$tree/btt-m8p-v2.sh" "$@" \
        > "$output" 2>&1 || status=$?
}

expect_config() { # LINE
    grep -qx "$1" "$tree/.config.board-m8p" || fail "config lacks $1"
}

expect_calls() { # PATTERN... - the recorded calls, in this order
    local expected got
    expected="$(printf '%s\n' "$@")"
    got="$(sed -E 's/ KCONFIG_CONFIG=[^ ]+ OUT=[^ ]+//; s/ -j[0-9]+//' "$calls")"
    [[ $got == "$expected" ]] || fail "expected calls:"$'\n'"$expected"
}

board=usb-Klipper_stm32h723xx_0001-if00

boards "$board"
run build
[[ $status == 0 ]] || fail "build exited $status"
expect_config 'CONFIG_MCU="stm32h723xx"'
expect_config 'CONFIG_CLOCK_REF_FREQ=25000000'
expect_config 'CONFIG_USBSERIAL=y'
expect_config 'CONFIG_FLASH_APPLICATION_ADDRESS=0x8020000'
expect_calls 'make clean' 'make'

run build --no-bootloader
[[ $status == 0 ]] || fail "build --no-bootloader exited $status"
expect_config 'CONFIG_FLASH_APPLICATION_ADDRESS=0x8000000'

run flash
[[ $status == 0 ]] || fail "flash exited $status"
expect_calls 'make clean' 'make' 'systemctl stop klipper' \
    "make flash FLASH_DEVICE=$serial/$board" 'systemctl start klipper'

STUB_FLASH_EXIT=1 run flash
[[ $status != 0 ]] || fail "a failed flash exited 0"
expect_calls 'make clean' 'make' 'systemctl stop klipper' \
    "make flash FLASH_DEVICE=$serial/$board" 'systemctl start klipper'

STUB_LATE_DFU=1 run flash
[[ $status == 0 ]] || fail "flash with a late DFU device exited $status"
expect_calls 'make clean' 'make' 'systemctl stop klipper' \
    "make flash FLASH_DEVICE=$serial/$board" \
    'make flash FLASH_DEVICE=0483:df11' 'systemctl start klipper'

STUB_LEAVE_ERROR=1 run flash
[[ $status == 0 ]] || fail "a written image reported as failed: exit $status"
expect_calls 'make clean' 'make' 'systemctl stop klipper' \
    "make flash FLASH_DEVICE=$serial/$board" 'systemctl start klipper'

# A board that was in DFU mode before is not the one this run asked to enter it.
STUB_FLASH_EXIT=1 STUB_LSUSB='ID 0483:df11' run flash --device /dev/other
[[ $status != 0 ]] || fail "a failed flash of another device exited 0"
expect_calls 'make clean' 'make' 'systemctl stop klipper' \
    'make flash FLASH_DEVICE=/dev/other' 'systemctl start klipper'

STUB_KLIPPER_INACTIVE=3 run flash
[[ $status == 0 ]] || fail "flash with Klipper stopped exited $status"
expect_calls 'make clean' 'make' "make flash FLASH_DEVICE=$serial/$board"

for state in printing paused; do
    STUB_PRINT_STATE=$state run flash
    [[ $status != 0 ]] || fail "flash while $state exited 0"
    expect_calls 'make clean' 'make'
done

boards "$board" usb-Klipper_stm32h723xx_0002-if00
run flash
[[ $status != 0 ]] || fail "flash with two boards exited 0"
expect_calls 'make clean' 'make'

run flash --device /dev/chosen
[[ $status == 0 ]] || fail "flash --device exited $status"
expect_calls 'make clean' 'make' 'systemctl stop klipper' \
    'make flash FLASH_DEVICE=/dev/chosen' 'systemctl start klipper'

boards
run flash
[[ $status != 0 ]] || fail "flash with no board exited 0"
expect_calls 'make clean' 'make'

STUB_LSUSB='Bus 001 Device 002: ID 0483:df11 STM DFU' run flash
[[ $status == 0 ]] || fail "flash in DFU mode exited $status"
expect_calls 'make clean' 'make' 'systemctl stop klipper' \
    'make flash FLASH_DEVICE=0483:df11' 'systemctl start klipper'

run install
[[ $status == 0 ]] || fail "install exited $status"
expect_calls 'install'

boards "$board"
run all
[[ $status == 0 ]] || fail "all exited $status"
expect_calls 'install' 'make clean' 'make' 'systemctl stop klipper' \
    "make flash FLASH_DEVICE=$serial/$board" 'systemctl start klipper'

for args in '' 'erase' 'flash --bogus'; do
    # shellcheck disable=SC2086 # each entry is a whole argument list
    run $args
    [[ $status != 0 ]] || fail "'$args' exited 0"
    expect_calls ''
done

echo "PASS: btt-m8p-v2.sh"
