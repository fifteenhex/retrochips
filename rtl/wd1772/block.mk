# WD1772 / WD1770 floppy disk controller. SPDX-License-Identifier: GPL-2.0-or-later
BLOCKS    += wd1772 wd1772_bus wd1770
PINS      += wd1772_pins
SRC_wd1772      := $(COMMON) rtl/wd1772/wd1772.sv
SRC_wd1770      := $(SRC_wd1772)
TOP_wd1770      := wd1772
PARAMS_wd1770   := -GWD1770=1
SRC_wd1772_bus  := $(SRC_wd1772) rtl/wd1772/wd1772_bus.sv
SRC_wd1772_pins := $(SRC_wd1772_bus) rtl/wd1772/wd1772_pins.sv
