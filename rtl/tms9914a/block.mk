# TI TMS9914A GPIB controller. SPDX-License-Identifier: GPL-2.0-or-later
BLOCKS += tms9914a tms9914a_bus
PINS   += tms9914a_pins
SRC_tms9914a      := $(COMMON) rtl/tms9914a/tms9914a.sv
SRC_tms9914a_bus  := $(SRC_tms9914a) rtl/tms9914a/tms9914a_bus.sv
SRC_tms9914a_pins := $(SRC_tms9914a_bus) rtl/tms9914a/tms9914a_pins.sv
