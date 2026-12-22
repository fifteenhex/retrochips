# mc68901.mk - the MC68901 MFP (rtl/mc68901/mc68901.sv) as retrochips_mc68901.h.
# SPDX-License-Identifier: GPL-2.0-or-later
MODELS += mc68901
SHIMS  += mc68901
TESTS  += test_mc68901
SRC_mc68901 := $(RTL)/common/rc_sync.sv $(RTL)/mc68901/mc68901_timer.sv \
               $(RTL)/mc68901/mc68901_usart.sv $(RTL)/mc68901/mc68901.sv
TOP_mc68901 := mc68901
PAR_mc68901 :=
