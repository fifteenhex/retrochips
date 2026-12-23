# SMS OMTI 8621 AT-bus Winchester/floppy controller board: its fixed-disk
# host interface, with the board's own processor replaced by a controller
# side port a host program plays. SPDX-License-Identifier: GPL-2.0-or-later
BLOCKS += omti8621
SRC_omti8621 := $(COMMON) rtl/omti8621/omti8621.sv
# the AT bus I/O cycle around it, and the edge connector
BLOCKS += omti8621_bus
PINS   += omti8621_pins
SRC_omti8621_bus  := $(SRC_omti8621) rtl/omti8621/omti8621_bus.sv
SRC_omti8621_pins := $(SRC_omti8621_bus) rtl/omti8621/omti8621_pins.sv
