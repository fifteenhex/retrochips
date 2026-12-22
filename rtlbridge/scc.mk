# scc.mk - the Z85C30 SCC (rtl/z85c30/) as retrochips_scc.h.
# SPDX-License-Identifier: GPL-2.0-or-later
MODELS += z85c30
SHIMS  += scc
TESTS  += test_scc
SRC_z85c30 := $(RTL)/common/rc_sync.sv $(RTL)/z85c30/z85c30_chan.sv $(RTL)/z85c30/z85c30.sv
TOP_z85c30 := z85c30
PAR_z85c30 :=
