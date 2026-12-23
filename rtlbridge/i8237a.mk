# i8237a.mk - the Intel 8237A DMA controller (rtl/i8237a/i8237a.sv) as
# retrochips_i8237a.h.
# SPDX-License-Identifier: GPL-2.0-or-later
MODELS += i8237a
SHIMS  += i8237a
TESTS  += test_i8237a
SRC_i8237a := $(RTL)/i8237a/i8237a.sv
TOP_i8237a := i8237a
