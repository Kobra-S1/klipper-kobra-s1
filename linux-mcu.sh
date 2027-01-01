#!/usr/bin/env bash
# Builds the Linux process MCU (klipper_mcu) from this Klipper tree and installs
# it on the host it runs on, for a [mcu] section with
# serial: /tmp/klipper_host_mcu.
#
# This file may be distributed under the terms of the GNU GPLv3 license.

set -euo pipefail

cd "$(dirname "$0")"
# shellcheck source=scripts/flash-common.sh
. scripts/flash-common.sh

# Apart from .config and out/, which may hold another MCU's build.
readonly CONFIG=.config.board-linux
readonly OUT=out/linux/
readonly SYSTEMD_DIR="${SYSTEMD_DIR:-/etc/systemd/system}"
readonly SERVICE=klipper-mcu
readonly MAKE=(make "KCONFIG_CONFIG=$CONFIG" "OUT=$OUT")

usage() {
    cat <<USAGE
Usage: ./linux-mcu.sh COMMAND

  build    write $CONFIG and build klipper_mcu
  flash    build, stop Klipper, install klipper_mcu, restart $SERVICE
           and start Klipper (asks for sudo)
USAGE
}

build() {
    echo 'CONFIG_MACH_LINUX=y' > "$CONFIG"
    "${MAKE[@]}" olddefconfig
    "${MAKE[@]}" clean
    "${MAKE[@]}" "-j$(nproc)"
}

# The install step restarts the service only if its unit file exists.
install_service() {
    [[ ! -e $SYSTEMD_DIR/$SERVICE.service ]] || return 0
    log "installing $SERVICE.service"
    sudo cp "scripts/$SERVICE.service" "$SYSTEMD_DIR/"
    sudo systemctl daemon-reload
    sudo systemctl enable "$SERVICE"
}

flash() {
    refuse_while_printing
    stop_klipper_until_exit
    install_service
    log "installing klipper_mcu"
    "${MAKE[@]}" flash
}

[[ $# -le 1 ]] || { usage >&2; die "unknown argument '$2'"; }
case "${1:-}" in
    build) build ;;
    flash)
        build
        flash
        ;;
    -h | --help) usage ;;
    *) usage >&2; die "unknown command '${1:-}'" ;;
esac
