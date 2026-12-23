#!/usr/bin/env bash
# The CL-CD2401's 100-pin MQFP. The data sheet (Intel 227-04631-0) is a
# text extraction here, not a PDF: the drawing of section 3.1 survives as
# four runs of pin numbers and four runs of names, one per line, and the
# text does not say which names go with which numbers. Two runs of 20
# and two of 30, so two pairings each; Table 1 (the pin descriptions,
# sheets 1-4) decides, read as the --check list. doc/cd2401.md has the
# table and the one disagreement (A[7:0]).
# SPDX-License-Identifier: GPL-2.0-or-later
doc=
for f in "${CD2401_TXT:-}" /workspace/files/retrochips-refs/cd2401/227-04631-0-CD2401.txt \
         /workspace/files/227-04631-0-CD2401.txt "$HOME/nm/mvme167/refs/227-04631-0-CD2401.txt"; do
    [ -n "$f" ] && [ -f "$f" ] && { doc=$f; break; }
done
[ -n "$doc" ] || { echo "cd2401: the data sheet text is not here"; exit 0; }
cd /tmp && exec python3 -I "$OLDPWD/tools/txt_qfp.py" "$doc" --pins 100 \
    --names 1095-1114 --names 1204-1233 --names 1235-1254 --names 1256-1285 \
    --numbers 1074-1093 --numbers 1121-1140 --numbers 1142-1171 --numbers 1173-1202 \
    --check 'CS*=1' --check 'SIZ[0]=3' --check 'SIZ[1]=4' --check 'CLK=5' --check 'BUSCLK=6' \
    --check 'BR*=7' --check 'BGIN*=9' --check 'BGOUT*=10' --check 'CD*[1]=11' --check 'BGACK*=12' \
    --check 'R/W*=13' --check 'AS*=14' --check 'DS*=15' --check 'DTACK*=16' --check 'IACKIN*=17' \
    --check 'CD*[2]=18' --check 'IACKOUT*=19' --check 'IREQ*[1]=21' --check 'CD*[3]=22' \
    --check 'IREQ*[2]=23' --check 'IREQ*[3]=24' --check 'RXCOUT[0]=25' --check 'RESET*=26' \
    --check 'DATDIR*=27' --check 'DATEN*=28' --check 'ADLD*=29' --check 'AEN*=30' \
    --check 'BYTESWAP=31' --check 'RXCOUT[1]=32' --check 'TEST=33' --check 'RXD[0]=34' \
    --check 'RXD[3]=38' --check 'TXD[0]=39' --check 'TXD[3]=42' --check 'RXCIN[0]=43' \
    --check 'TXCIN[0]=44' --check 'RXCOUT[3]=47' --check 'TXCIN[3]=52' --check 'DSR*[0]=53' \
    --check 'CTS*[0]=54' --check 'TXCOUT/DTR*[0]=55' --check 'RTS*[0]=56' --check 'RTS*[3]=69' \
    --check 'A[0]=71' --check 'A[7]=78' --check 'A/D[15]=80' --check 'A/D[14]=81' \
    --check 'CD*[0]=85' --check 'A/D[0]=98' --check 'BERR*=100' "$@"
