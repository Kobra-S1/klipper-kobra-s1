#!/usr/bin/env bash
# Tests linux-mcu.sh: the Kconfig it writes, and what it does to the running
# host while installing. Kconfig is evaluated for real; the compiler run, the
# install step and the services are stubs that record their calls.
#
# Usage: scripts/test-linux-mcu.sh
#
# This file may be distributed under the terms of the GNU GPLv3 license.

set -euo pipefail

repo="$(cd "$(dirname "$0")/.." && pwd)"
work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT
tree="$work/tree"
bin="$work/bin"
systemd="$work/systemd"
calls="$work/calls"
output="$work/output"
real_make="$(command -v make)"

mkdir -p "$tree/lib" "$bin"
cp -r "$repo/Makefile" "$repo/src" "$repo/scripts" "$tree/"
cp -r "$repo/lib/kconfiglib" "$tree/lib/"
cp "$repo/linux-mcu.sh" "$tree/"

stub() { # NAME BODY
    printf '#!/usr/bin/env bash\n%s\n' "$2" > "$bin/$1"
    chmod +x "$bin/$1"
}
stub make "case \"\$*\" in
  *olddefconfig*) exec '$real_make' \"\$@\" ;;
esac
echo \"make \$*\" >> '$calls'
case \"\$*\" in *flash*) exit \"\${STUB_FLASH_EXIT:-0}\" ;; esac"
stub sudo 'exec "$@"'
stub systemctl "case \"\$1\" in
  is-active) exit \"\${STUB_KLIPPER_INACTIVE:-0}\" ;;
  *) echo \"systemctl \$*\" >> '$calls' ;;
esac"
# shellcheck disable=SC2016 # the stub expands this when it runs
stub curl 'echo "{\"result\": {\"status\": {\"print_stats\": {\"state\": \"${STUB_PRINT_STATE:-standby}\"}}}}"'

fail() {
    echo "FAIL: $*" >&2
    sed 's/^/  output: /' "$output" >&2
    sed 's/^/  call: /' "$calls" >&2
    exit 1
}

service() { # present|absent - whether klipper-mcu.service is installed
    rm -rf "$systemd"
    mkdir -p "$systemd"
    [[ $1 == absent ]] || touch "$systemd/klipper-mcu.service"
}

run() { # ARGS... - runs the script; sets $status
    : > "$calls"
    status=0
    PATH="$bin:$PATH" SYSTEMD_DIR="$systemd" "$tree/linux-mcu.sh" "$@" \
        > "$output" 2>&1 || status=$?
}

expect_calls() { # PATTERN... - the recorded calls, in this order
    local expected got
    expected="$(printf '%s\n' "$@")"
    got="$(sed -E 's/ KCONFIG_CONFIG=[^ ]+ OUT=[^ ]+//; s/ -j[0-9]+//' "$calls")"
    [[ $got == "$expected" ]] || fail "expected calls:"$'\n'"$expected"
}

service present
run build
[[ $status == 0 ]] || fail "build exited $status"
grep -qx 'CONFIG_MACH_LINUX=y' "$tree/.config.board-linux" \
    || fail "config is not a Linux process build"
expect_calls 'make clean' 'make'

run flash
[[ $status == 0 ]] || fail "flash exited $status"
expect_calls 'make clean' 'make' 'systemctl stop klipper' 'make flash' \
    'systemctl start klipper'

STUB_FLASH_EXIT=1 run flash
[[ $status != 0 ]] || fail "a failed flash exited 0"
expect_calls 'make clean' 'make' 'systemctl stop klipper' 'make flash' \
    'systemctl start klipper'

for state in printing paused; do
    STUB_PRINT_STATE=$state run flash
    [[ $status != 0 ]] || fail "flash while $state exited 0"
    expect_calls 'make clean' 'make'
done

# The flash step restarts klipper-mcu only if its unit is already there.
service absent
run flash
[[ $status == 0 ]] || fail "first install exited $status"
expect_calls 'make clean' 'make' 'systemctl stop klipper' \
    'systemctl daemon-reload' 'systemctl enable klipper-mcu' 'make flash' \
    'systemctl start klipper'
cmp -s "$systemd/klipper-mcu.service" "$repo/scripts/klipper-mcu.service" \
    || fail "the service file was not installed"

for args in '' 'erase' 'flash --bogus'; do
    # shellcheck disable=SC2086 # each entry is a whole argument list
    run $args
    [[ $status != 0 ]] || fail "'$args' exited 0"
    expect_calls ''
done

echo "PASS: linux-mcu.sh"
