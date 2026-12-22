# MK48T02 timekeeper RAM (and the MK48T08 as a parameter set).
# SPDX-License-Identifier: GPL-2.0-or-later
BLOCKS += mk48t02 mk48t08 mk48t02_bus
PINS   += mk48t02_pins
SRC_mk48t02      := rtl/mk48t02/mk48t02.sv
SRC_mk48t08      := $(SRC_mk48t02)
TOP_mk48t08      := mk48t02
PARAMS_mk48t08   := -GABITS=13 -GKICK_START=0 -GCAL_CYCLES=256
SRC_mk48t02_bus  := $(SRC_mk48t02) rtl/mk48t02/mk48t02_bus.sv
SRC_mk48t02_pins := $(SRC_mk48t02_bus) rtl/mk48t02/mk48t02_pins.sv
