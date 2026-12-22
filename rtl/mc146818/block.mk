# MC146818 real-time clock. SPDX-License-Identifier: GPL-2.0-or-later
BLOCKS += mc146818 mc146818_bus
PINS   += mc146818_pins
SRC_mc146818      := rtl/mc146818/mc146818.sv
SRC_mc146818_bus  := $(SRC_mc146818) rtl/mc146818/mc146818_bus.sv
SRC_mc146818_pins := $(SRC_mc146818_bus) rtl/mc146818/mc146818_pins.sv
