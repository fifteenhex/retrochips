# mk48t02.mk - the MK48T02 timekeeper RAM (rtl/mk48t02/mk48t02.sv) and
# its MK48T08 build, as retrochips_mk48t02.h.
# SPDX-License-Identifier: GPL-2.0-or-later
MODELS += mk48t02 mk48t08
SHIMS  += mk48t02
TESTS  += test_mk48t02
SRC_mk48t02 := $(RTL)/mk48t02/mk48t02.sv
TOP_mk48t02 := mk48t02
PAR_mk48t02 :=
SRC_mk48t08 := $(RTL)/mk48t02/mk48t02.sv
TOP_mk48t08 := mk48t02
PAR_mk48t08 := -GABITS=13 -GKICK_START=0 -GCAL_CYCLES=256
