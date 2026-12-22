# MC6850 ACIA. SPDX-License-Identifier: GPL-2.0-or-later
BLOCKS += mc6850 mc6850_bus
PINS   += mc6850_pins
SRC_mc6850      := $(COMMON) rtl/mc6850/mc6850.sv
SRC_mc6850_bus  := $(SRC_mc6850) rtl/mc6850/mc6850_bus.sv
SRC_mc6850_pins := $(SRC_mc6850_bus) rtl/mc6850/mc6850_pins.sv
