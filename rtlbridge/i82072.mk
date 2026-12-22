# i82072.mk - the Intel 82072 floppy disk controller as retrochips_i82072.h,
# with four drives (i82072_drive.h) on its pins.
# SPDX-License-Identifier: GPL-2.0-or-later
MODELS += i82072
SHIMS  += i82072
TESTS  += test_i82072
SRC_i82072 := $(RTL)/common/rc_sync.sv $(RTL)/i82072/i82072_mfm.sv $(RTL)/i82072/i82072.sv
TOP_i82072 := i82072
