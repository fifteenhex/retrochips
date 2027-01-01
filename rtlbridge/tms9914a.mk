# tms9914a.mk - the TMS9914A GPIB controller (rtl/tms9914a/tms9914a.sv) as
# retrochips_tms9914a.h.
# SPDX-License-Identifier: GPL-2.0-or-later
MODELS += tms9914a
SHIMS  += tms9914a
TESTS  += test_tms9914a
SRC_tms9914a := $(RTL)/tms9914a/tms9914a.sv
TOP_tms9914a := tms9914a
PAR_tms9914a :=
