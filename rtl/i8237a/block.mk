# Intel 8237A DMA controller: the core; two cores cascaded as a PC/AT's
# are (tb/i8237a_pair_tb_top.sv, a test top); the core behind its real
# bus cycle; the 40-pin DIP pads.
# SPDX-License-Identifier: GPL-2.0-or-later
BLOCKS += i8237a
SRC_i8237a := rtl/i8237a/i8237a.sv
# two cores as a PC/AT's: controller 1 cascaded into controller 2's channel 0
BLOCKS += i8237a_pair
SRC_i8237a_pair      := rtl/i8237a/i8237a.sv tb/i8237a_pair_tb_top.sv
TOP_i8237a_pair      := i8237a_pair_tb_top
AREA_TOP_i8237a_pair := i8237a
# the core behind its real pins and bus cycle, and the 40-pin DIP pads
BLOCKS += i8237a_bus
PINS   += i8237a_pins
SRC_i8237a_bus  := $(SRC_i8237a) rtl/i8237a/i8237a_bus.sv
SRC_i8237a_pins := $(SRC_i8237a_bus) rtl/i8237a/i8237a_pins.sv
