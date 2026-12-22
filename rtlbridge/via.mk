# via.mk - the 6522 VIA (rtl/via6522/via6522.sv) as retrochips_via.h.
# SPDX-License-Identifier: GPL-2.0-or-later
MODELS += via6522
SHIMS  += via
TESTS  += test_via
SRC_via6522 := $(RTL)/common/rc_sync.sv $(RTL)/via6522/via6522.sv
TOP_via6522 := via6522
PAR_via6522 :=
# The same core without its counters (HAS_TIMERS=0 HAS_SR=0 IFR0_LIVE=1).
MODELS += via6522_ports
SRC_via6522_ports := $(SRC_via6522)
TOP_via6522_ports := via6522
PAR_via6522_ports := -GHAS_TIMERS=0 -GHAS_SR=0 -GIFR0_LIVE=1
