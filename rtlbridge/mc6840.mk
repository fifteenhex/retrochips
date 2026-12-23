# mc6840.mk - the MC6840 PTM (rtl/mc6840/mc6840.sv) as retrochips_mc6840.h.
# SPDX-License-Identifier: GPL-2.0-or-later
MODELS += mc6840
SHIMS  += mc6840
TESTS  += test_mc6840
SRC_mc6840 := $(RTL)/mc6840/mc6840.sv
TOP_mc6840 := mc6840
PAR_mc6840 :=
