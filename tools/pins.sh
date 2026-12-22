#!/usr/bin/env bash
# pins.sh - re-run every part's pin-table extraction (tools/pins/<part>.sh).
#
# Each script runs the extraction exactly as its doc records it, against
# the document in /workspace/files/*-refs/, and must exit 0 (every pin
# found once). A part whose document is absent is reported and skipped.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
rc=0
for s in tools/pins/*.sh; do
    p=$(basename "$s" .sh)
    if out=$(bash "$s" 2>&1); then
        echo "pins-$p: $(echo "$out" | grep -E 'pins found|of [0-9]+ pins' | tail -1)"
    else
        echo "pins-$p: FAILED"; echo "$out" | tail -20; rc=1
    fi
done
exit $rc
