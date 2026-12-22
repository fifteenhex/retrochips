# 6522 VIA. SPDX-License-Identifier: GPL-2.0-or-later
BLOCKS += via6522 via6522_bus
PINS   += via6522_pins
SRC_via6522      := $(COMMON) rtl/via6522/via6522.sv
SRC_via6522_bus  := $(SRC_via6522) rtl/via6522/via6522_bus.sv
SRC_via6522_pins := $(SRC_via6522_bus) rtl/via6522/via6522_pins.sv
