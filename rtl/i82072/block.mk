# Intel 82072 floppy disk controller. SPDX-License-Identifier: GPL-2.0-or-later
BLOCKS    += i82072
LINT_ONLY += i82072_mfm
SRC_i82072_mfm := rtl/i82072/i82072_mfm.sv
SRC_i82072     := $(COMMON) rtl/i82072/i82072_mfm.sv rtl/i82072/i82072.sv
