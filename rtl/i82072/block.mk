# Intel 82072 floppy disk controller. SPDX-License-Identifier: GPL-2.0-or-later
BLOCKS    += i82072 i82072_bus
PINS      += i82072_pins
LINT_ONLY += i82072_mfm
SRC_i82072_mfm  := rtl/i82072/i82072_mfm.sv
SRC_i82072      := $(COMMON) rtl/i82072/i82072_mfm.sv rtl/i82072/i82072.sv
SRC_i82072_bus  := $(SRC_i82072) rtl/i82072/i82072_bus.sv
SRC_i82072_pins := $(SRC_i82072_bus) rtl/i82072/i82072_pins.sv
