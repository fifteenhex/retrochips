# SMS OMTI 8621 AT-bus Winchester/floppy controller board: its fixed-disk
# host interface, with the board's own processor replaced by a controller
# side port a host program plays. SPDX-License-Identifier: GPL-2.0-or-later
BLOCKS += omti8621
SRC_omti8621 := $(COMMON) rtl/omti8621/omti8621.sv
# the AT bus I/O cycle around it, and the edge connector
BLOCKS += omti8621_bus
PINS   += omti8621_pins
SRC_omti8621_bus  := $(SRC_omti8621) rtl/omti8621/omti8621_bus.sv
# the floppy section: a 765 worked by the host, its disk behind an image port
BLOCKS += omti8621_fd
SRC_omti8621_fd := rtl/omti8621/omti8621_fd.sv
BLOCKS += omti8621_fd_bus
SRC_omti8621_fd_bus := $(SRC_omti8621_fd) rtl/omti8621/omti8621_fd_bus.sv
# the whole board: both sections behind one connector
BLOCKS += omti8621_board
SRC_omti8621_board := $(SRC_omti8621_bus) $(SRC_omti8621_fd_bus) rtl/omti8621/omti8621_board.sv
SRC_omti8621_pins := $(SRC_omti8621_board) rtl/omti8621/omti8621_pins.sv
