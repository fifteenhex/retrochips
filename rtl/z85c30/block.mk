# Z85C30 SCC. SPDX-License-Identifier: GPL-2.0-or-later
BLOCKS += z85c30 z85c30_bus
PINS   += z85c30_pins
SRC_z85c30      := $(COMMON) rtl/z85c30/z85c30_chan.sv rtl/z85c30/z85c30.sv
SRC_z85c30_bus  := $(SRC_z85c30) rtl/z85c30/z85c30_bus.sv
SRC_z85c30_pins := $(SRC_z85c30_bus) rtl/z85c30/z85c30_pins.sv
# the same core with the SE/30 build's synchronous bit cell (16 RTxC cycles)
BLOCKS += z85c30_sdlc16
TOP_z85c30_sdlc16    := z85c30
SRC_z85c30_sdlc16    := $(SRC_z85c30)
PARAMS_z85c30_sdlc16 := -GSYNC_CELL=16
