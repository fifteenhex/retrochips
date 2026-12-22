# am7990.mk - the Am7990 LANCE (rtl/am7990/am7990.sv) as retrochips_am7990.h.
# SPDX-License-Identifier: GPL-2.0-or-later
MODELS += am7990
SHIMS  += am7990
TESTS  += test_am7990
SRC_am7990 := $(RTL)/am7990/am7990_tx.sv $(RTL)/am7990/am7990_rx.sv $(RTL)/am7990/am7990.sv
TOP_am7990 := am7990
PAR_am7990 :=
