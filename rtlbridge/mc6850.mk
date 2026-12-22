# mc6850.mk - the MC6850 ACIA (rtl/mc6850/mc6850.sv) as retrochips_mc6850.h.
# SPDX-License-Identifier: GPL-2.0-or-later
MODELS += mc6850
SHIMS  += mc6850
TESTS  += test_mc6850
SRC_mc6850 := $(RTL)/common/rc_sync.sv $(RTL)/mc6850/mc6850.sv
TOP_mc6850 := mc6850
PAR_mc6850 := -GSYNC_INPUTS=0
