# shellcheck shell=bash
# Shared by the scripts that flash a micro-controller from the Klipper host
# (btt-m8p-v2.sh, linux-mcu.sh): logging, and keeping Klipper out of the way
# while flashing. Source it; it runs nothing by itself.

readonly STATE_URL='http://localhost:7125/printer/objects/query?print_stats'

log() { echo "[INFO] ${0##*/}: $*" >&2; }
warn() { echo "[WARN] ${0##*/}: $*" >&2; }
die() { echo "[ERROR] ${0##*/}: $*" >&2; exit 1; }

refuse_while_printing() {
    local reply
    if ! reply="$(curl -sS --max-time 5 "$STATE_URL" 2>&1)"; then
        warn "cannot read the print state from Moonraker: $reply"
        return
    fi
    if grep -qE '"state": *"(printing|paused)"' <<< "$reply"; then
        die "a print is running or paused; flashing would end it"
    fi
}

# Starts Klipper again when the script exits, however it exits. Replaces any
# EXIT trap of the caller. Does nothing if Klipper is not running.
stop_klipper_until_exit() {
    systemctl is-active --quiet klipper || return 0
    log "stopping Klipper"
    sudo systemctl stop klipper
    trap 'log "starting Klipper"; sudo systemctl start klipper' EXIT
}
