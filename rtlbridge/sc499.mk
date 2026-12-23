# sc499.mk - the Archive SC-499 tape controller board (rtl/sc499/sc499.sv)
# as retrochips_sc499.h.
# SPDX-License-Identifier: GPL-2.0-or-later
MODELS += sc499
SHIMS  += sc499
TESTS  += test_sc499
SRC_sc499 := $(RTL)/sc499/sc499.sv
TOP_sc499 := sc499
PAR_sc499 :=
