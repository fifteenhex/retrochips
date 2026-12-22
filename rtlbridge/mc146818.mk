# mc146818.mk - the MC146818 RTC (rtl/mc146818/mc146818.sv) as
# retrochips_mc146818.h.
# SPDX-License-Identifier: GPL-2.0-or-later
MODELS += mc146818
SHIMS  += mc146818
TESTS  += test_mc146818
SRC_mc146818 := $(RTL)/mc146818/mc146818.sv
TOP_mc146818 := mc146818
PAR_mc146818 :=
