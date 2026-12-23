# Intel 8259A programmable interrupt controller.
#
# The core's testbench drives a master and a slave together through
# tb/i8259a_tb_top.sv (two cores, ports prefixed m_ and s_; the bench
# wires CAS and INT between them); `make area` measures one chip.
#
# SPDX-License-Identifier: GPL-2.0-or-later
BLOCKS    += i8259a i8259a_bus
PINS      += i8259a_pins
SRC_i8259a_core := $(COMMON) rtl/i8259a/i8259a.sv
SRC_i8259a      := $(SRC_i8259a_core) tb/i8259a_tb_top.sv
TOP_i8259a      := i8259a_tb_top
AREA_TOP_i8259a := i8259a
SRC_i8259a_bus  := $(SRC_i8259a_core) rtl/i8259a/i8259a_bus.sv
SRC_i8259a_pins := $(SRC_i8259a_bus) rtl/i8259a/i8259a_pins.sv
