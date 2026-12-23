# SCN2681 DUART. SPDX-License-Identifier: GPL-2.0-or-later
BLOCKS += scn2681 scn2681_bus
PINS   += scn2681_pins
SRC_scn2681      := $(COMMON) rtl/scn2681/scn2681_clksel.sv rtl/scn2681/scn2681_ct.sv \
                    rtl/scn2681/scn2681_chan.sv rtl/scn2681/scn2681.sv
SRC_scn2681_bus  := $(SRC_scn2681) rtl/scn2681/scn2681_bus.sv
SRC_scn2681_pins := $(SRC_scn2681_bus) rtl/scn2681/scn2681_pins.sv
