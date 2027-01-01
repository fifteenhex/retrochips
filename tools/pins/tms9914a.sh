#!/usr/bin/env bash
# The TMS9914A's 40-pin DIP, from the TI data manual (Dec 1982, PDF pages 20-21,
# book pp.2-13/2-14): the Terminal Assignments and Functions table is the
# extraction (tools/pin_desc.py) and the pin-assignment drawing on the same page
# is the second witness (tools/dip_names.py: names only, numbered by package
# order). The text layer garbles most names (DIO as 0108, Q as O, 0 for the
# clock, 1B for 18), so every reading is given here, each confirmed against a
# 110 dpi rendering of the page. doc/tms9914a.md has the table.
# SPDX-License-Identifier: GPL-2.0-or-later
set -e
R=/workspace/files/hp300-refs/datasheets/TMS9914A_General_Purpose_Interface_Bus_Controller_Data_Manual_Dec82.pdf
T=$PWD/tools
cd /tmp
echo "== table (pin_desc.py)"
python3 "$T/pin_desc.py" "$R" 20-21 40 30,60 95,120 --read-num 1B=18 \
    --read-as ACCRO=ACCRQ --read-as RSO=RS0 --read-as 'RESET"=RESET' \
    --read-as NOAC=NDAC --read-as NRFO=NRFD --read-as OAV=DAV --read-as SRO=SRQ \
    --read-as 0=CLK --read-as DO=D0 \
    --read-as 07=D7 --read-as 06=D6 --read-as 05=D5 --read-as 04=D4 \
    --read-as 03=D3 --read-as 02=D2 --read-as 01=D1 \
    --read-as 0101=DIO1 --read-as 0102=DIO2 --read-as 0103=DIO3 --read-as 0104=DIO4 \
    --read-as 0105=DIO5 --read-as 0106=DIO6 --read-as 0107=DIO7 --read-as 0108=DIO8 \
    2>&1 | grep -v "not a number list\|deprecated"
echo "== drawing (dip_names.py)"
python3 "$T/dip_names.py" "$R" 20 88,300 350,375 424,430 40 \
    "A'CC'Ra=ACCRQ" "Ac'CGR=ACCGR" 081N=DBIN "iiifi'=INT" "'REsET=RESET" COriiT=CONT \
    0=CLK "IFe=IFC" SRO=SRQ OAV=DAV RSO=RS0 DO=D0 \
    07=D7 06=D6 05=D5 04=D4 03=D3 02=D2 01=D1 \
    0101=DIO1 0102=DIO2 0103=DIO3 0104=DIO4 0105=DIO5 0106=DIO6 0107=DIO7 0108=DIO8 \
    2>&1 | grep -v deprecated
