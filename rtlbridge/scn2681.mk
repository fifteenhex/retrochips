# scn2681.mk - the SCN2681 DUART (rtl/scn2681/) as retrochips_scn2681.h.
# SPDX-License-Identifier: GPL-2.0-or-later
MODELS += scn2681
SHIMS  += scn2681
TESTS  += test_scn2681
SRC_scn2681 := $(RTL)/common/rc_sync.sv $(RTL)/scn2681/scn2681_clksel.sv \
               $(RTL)/scn2681/scn2681_ct.sv $(RTL)/scn2681/scn2681_chan.sv \
               $(RTL)/scn2681/scn2681.sv
TOP_scn2681 := scn2681
PAR_scn2681 := -GSYNC_INPUTS=0
