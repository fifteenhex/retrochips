# Z85C30 SCC. SPDX-License-Identifier: GPL-2.0-or-later
BLOCKS += z85c30 z85c30_bus
PINS   += z85c30_pins
SRC_z85c30      := $(COMMON) rtl/z85c30/z85c30_chan.sv rtl/z85c30/z85c30.sv
SRC_z85c30_bus  := $(SRC_z85c30) rtl/z85c30/z85c30_bus.sv
SRC_z85c30_pins := $(SRC_z85c30_bus) rtl/z85c30/z85c30_pins.sv
