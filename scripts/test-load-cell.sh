#!/usr/bin/env bash
# The tests of upstream's load cell probe as this fork extends it: tap
# rejection, sample clustering, substitute mesh points, and the sensor and
# host behaviour around a probing move.
#
# Usage: scripts/test-load-cell.sh   (PYTHON needs klippy's requirements)
#
# This file may be distributed under the terms of the GNU GPLv3 license.

set -euo pipefail

cd "$(dirname "$0")/.."
PYTHON="${PYTHON:-python3}"

# run_tests FLOOR NAME: fails when the file fails or ran fewer than FLOOR tests
run_tests() {
    local floor="$1" file="test/load_cell/test_$2.py" out count
    out=$("$PYTHON" "$file" 2>&1) \
        || { printf '%s\n' "$out"; echo "FAIL: $file" >&2; exit 1; }
    count=$(sed -n 's/^ok: \([0-9]*\) tests$/\1/p' <<< "$out")
    if [ "${count:-0}" -lt "$floor" ]; then
        echo "FAIL: $file ran ${count:-0} tests, expected $floor" >&2
        exit 1
    fi
    echo "PASS: $file ($count tests)"
}

run_tests 3 garbage_collection
run_tests 3 load_cell_on_demand
run_tests 5 load_cell_probe_collector
run_tests 8 load_cell_tap_fit
run_tests 11 probe_samples_cluster
run_tests 9 probe_points_substitute
