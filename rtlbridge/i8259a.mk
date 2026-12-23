# i8259a.mk - the 8259A PIC (rtl/i8259a/i8259a.sv) as retrochips_i8259a.h.
# A cascaded pair is two instances of the one model, wired in the shim.
# SPDX-License-Identifier: GPL-2.0-or-later
MODELS += i8259a
SHIMS  += i8259a
TESTS  += test_i8259a
SRC_i8259a := $(RTL)/common/rc_sync.sv $(RTL)/i8259a/i8259a.sv
TOP_i8259a := i8259a
PAR_i8259a :=
