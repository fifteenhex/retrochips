# NS16550 / PC16550D UART. SPDX-License-Identifier: GPL-2.0-or-later
BLOCKS += ns16550 ns16550_bus
PINS   += ns16550_pins
SRC_ns16550      := $(COMMON) rtl/ns16550/ns16550.sv
SRC_ns16550_bus  := $(SRC_ns16550) rtl/ns16550/ns16550_bus.sv
SRC_ns16550_pins := $(SRC_ns16550_bus) rtl/ns16550/ns16550_pins.sv
