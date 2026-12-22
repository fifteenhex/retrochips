# Cirrus Logic CL-GD5446 VGA GUI controller. SPDX-License-Identifier: GPL-2.0-or-later
# gd5446_blt has no bench of its own: tb_gd5446 tests it inside the chip.
BLOCKS    += gd5446
LINT_ONLY += gd5446_blt gd5446_bus
AREA_ONLY += gd5446_blt
PINS      += gd5446_pins
SRC_gd5446_blt  := rtl/gd5446/gd5446_blt.sv
SRC_gd5446_scan := rtl/gd5446/gd5446_scan.sv
SRC_gd5446      := $(SRC_gd5446_blt) $(SRC_gd5446_scan) rtl/gd5446/gd5446.sv
SRC_gd5446_bus  := rtl/gd5446/gd5446_bus.sv
SRC_gd5446_pins := $(SRC_gd5446) $(SRC_gd5446_bus) rtl/gd5446/gd5446_pins.sv
