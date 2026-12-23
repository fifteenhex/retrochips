# cd2401.mk - the CL-CD2401 (rtl/cd2401/) as retrochips_cd2401.h.
# SPDX-License-Identifier: GPL-2.0-or-later
MODELS += cd2401
SHIMS  += cd2401
TESTS  += test_cd2401
SRC_cd2401 := $(RTL)/common/rc_sync.sv $(RTL)/cd2401/cd2401_chan.sv $(RTL)/cd2401/cd2401.sv
TOP_cd2401 := cd2401
PAR_cd2401 :=
