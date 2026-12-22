# MC68901 multi-function peripheral. SPDX-License-Identifier: GPL-2.0-or-later
BLOCKS    += mc68901 mc68901_bus
LINT_ONLY += mc68901_timer mc68901_usart
PINS      += mc68901_pins
SRC_mc68901_timer := rtl/mc68901/mc68901_timer.sv
SRC_mc68901_usart := rtl/mc68901/mc68901_usart.sv
SRC_mc68901       := $(COMMON) $(SRC_mc68901_timer) $(SRC_mc68901_usart) rtl/mc68901/mc68901.sv
SRC_mc68901_bus   := $(SRC_mc68901) rtl/mc68901/mc68901_bus.sv
SRC_mc68901_pins  := $(SRC_mc68901_bus) rtl/mc68901/mc68901_pins.sv
AREA_ONLY += mc68901_timer mc68901_usart
