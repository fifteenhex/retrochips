# ns16550.mk - the 16550 UART (rtl/ns16550/ns16550.sv) as retrochips_ns16550.h.
# SPDX-License-Identifier: GPL-2.0-or-later
MODELS += ns16550
SHIMS  += ns16550
TESTS  += test_ns16550
SRC_ns16550 := $(RTL)/common/rc_sync.sv $(RTL)/ns16550/ns16550.sv
TOP_ns16550 := ns16550
PAR_ns16550 :=
