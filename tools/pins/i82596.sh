#!/usr/bin/env bash
# The 82596CA's 132-pin PGA: "82596CA PGA Cross Reference by Pin Name",
# page 1-65 of the 82596CA data sheet (Intel 1996 Networking databook;
# page 6 of the extract 82596ca.pdf; doc/i82596.md, "Pins"). The text
# layer is OCR, so names and pin cells are repaired with --read-as; every
# repair was read from the page rendered at 110 and 250 dpi. Then the
# 82596DX table (data sheet 290219-006 page 7, a clean text layer) is
# extracted the same way, and the two packages must occupy the same 132
# positions.
# SPDX-License-Identifier: GPL-2.0-or-later
set -o pipefail
T=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/tools/pga_xref.py
R=/workspace/files/retrochips-refs/i82596
cd /tmp || exit 1
RA=()
for n in 0 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20 21 22 23 24 25 26 27 29 30 31; do
    RA+=(--read-as "name:0$n=D$n")
done
ca=$(python3 "$T" "$R/82596ca.pdf" 6 132 --y 116,435 \
    --pair 50,70:88,110 --pair 125,150:160,185 --pair 200,240:245,270 \
    --pair 285,310:320,345 --fixed VCC:360,390 --fixed VSS:400,430 --rings 3 --positions \
    "${RA[@]}" --read-as name:02B=D28 --read-as name:A1B=A18 --read-as name:A2B=A28 \
    --read-as name:AOS=ADS --read-as name:AHOLO=AHOLD --read-as name:BEO=BE0 \
    --read-as name:BROY=BRDY --read-as name:HLOA=HLDA --read-as name:OPO=DP0 \
    --read-as name:OP1=DP1 --read-as name:OP2=DP2 --read-as name:OP3=DP3 \
    --read-as name:COT=CDT --read-as name:RxO=RxD --read-as name:TxO=TxD \
    --read-as name:REAOY=READY --read-as name:wlF5.=W/R \
    --read-as pin:01=D1 --read-as pin:02=D2 --read-as pin:03=D3 --read-as pin:012=D12 \
    --read-as pin:013=D13 --read-as pin:014=D14 --read-as pin:BB=B8 --read-as pin:CB=C8 \
    --read-as pin:PB=P8)
rc=$?
echo "$ca" | grep -v '^positions:'
dx=$(python3 "$T" "$R/i82596.pdf" 7 132 --y 145,470 --pair 90,110:125,150 \
    --pair 160,180:195,220 --pair 225,260:265,300 --pair 300,320:335,360 \
    --fixed NC:375,400 --fixed VCC:410,440 --fixed VSS:445,470 --rings 3 --positions) || rc=1
echo "82596DX (290219-006 p. 7): $(echo "$dx" | tail -1)"
if [ "$(echo "$ca" | grep '^positions:')" != "$(echo "$dx" | grep '^positions:')" ]; then
    echo "82596CA and 82596DX positions DIFFER"; rc=1
else
    echo "82596CA and 82596DX occupy the same positions"
fi
echo "$(echo "$ca" | tail -1)"
exit $rc
