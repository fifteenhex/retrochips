# Am7990 LANCE: the core, and the core behind its DAL bus cycle.
# SPDX-License-Identifier: GPL-2.0-or-later
BLOCKS += am7990 am7990_bus
SRC_am7990     := $(COMMON) rtl/am7990/am7990_tx.sv rtl/am7990/am7990_rx.sv rtl/am7990/am7990.sv
SRC_am7990_bus := $(SRC_am7990) rtl/am7990/am7990_bus.sv
PINS   += am7990_pins
SRC_am7990_pins := $(SRC_am7990_bus) rtl/am7990/am7990_pins.sv
