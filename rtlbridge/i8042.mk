# i8042.mk - the 8042 keyboard controller (rtl/i8042/i8042.sv) as retrochips_i8042.h.
# SPDX-License-Identifier: GPL-2.0-or-later
MODELS += i8042
SHIMS  += i8042
TESTS  += test_i8042
SRC_i8042 := $(RTL)/common/rc_sync.sv $(RTL)/i8042/i8042_xlat.sv $(RTL)/i8042/i8042_ps2.sv $(RTL)/i8042/i8042.sv
TOP_i8042 := i8042
PAR_i8042 :=
