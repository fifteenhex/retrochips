# MC6840 PTM. SPDX-License-Identifier: GPL-2.0-or-later
BLOCKS += mc6840 mc6840_bus
PINS   += mc6840_pins
SRC_mc6840      := rtl/mc6840/mc6840.sv
SRC_mc6840_bus  := $(SRC_mc6840) rtl/mc6840/mc6840_bus.sv
SRC_mc6840_pins := $(SRC_mc6840_bus) rtl/mc6840/mc6840_pins.sv
