# Cirrus Logic CL-GD5446 VGA GUI controller. SPDX-License-Identifier: GPL-2.0-or-later
BLOCKS    += gd5446 gd5446_blt
LINT_ONLY += gd5446_bus
PINS      += gd5446_pins
SRC_gd5446_blt  := rtl/gd5446/gd5446_blt.sv
SRC_gd5446_scan := rtl/gd5446/gd5446_scan.sv
SRC_gd5446      := $(SRC_gd5446_blt) $(SRC_gd5446_scan) rtl/gd5446/gd5446.sv
SRC_gd5446_bus  := rtl/gd5446/gd5446_bus.sv
SRC_gd5446_pins := $(SRC_gd5446) $(SRC_gd5446_bus) rtl/gd5446/gd5446_pins.sv
