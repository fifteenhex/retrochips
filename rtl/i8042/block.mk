# 8042 keyboard controller. SPDX-License-Identifier: GPL-2.0-or-later
BLOCKS    += i8042 i8042_bus
PINS      += i8042_pins
LINT_ONLY += i8042_ps2 i8042_xlat
SRC_i8042_xlat := rtl/i8042/i8042_xlat.sv
SRC_i8042_ps2  := $(COMMON) rtl/i8042/i8042_ps2.sv
SRC_i8042      := $(COMMON) rtl/i8042/i8042_xlat.sv rtl/i8042/i8042_ps2.sv rtl/i8042/i8042.sv
SRC_i8042_bus  := $(SRC_i8042) rtl/i8042/i8042_bus.sv
SRC_i8042_pins := $(SRC_i8042_bus) rtl/i8042/i8042_pins.sv
