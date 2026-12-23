# Archive SC-499 cartridge tape controller board, at its AT-bus host
# interface, with the tape work on a drive-side port (doc/sc499.md).
# SPDX-License-Identifier: GPL-2.0-or-later
BLOCKS += sc499
SRC_sc499 := rtl/sc499/sc499.sv
# the core behind the AT-bus pins: address decode, /IOR, /IOW, /DACK cycles
BLOCKS += sc499_bus
SRC_sc499_bus := $(SRC_sc499) rtl/sc499/sc499_bus.sv
# the J1 edge connector (tools/pins/sc499.sh)
PINS += sc499_pins
SRC_sc499_pins := $(SRC_sc499_bus) rtl/sc499/sc499_pins.sv
