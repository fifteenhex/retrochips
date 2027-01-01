# Intel 82596 LAN coprocessor. SPDX-License-Identifier: GPL-2.0-or-later
BLOCKS += i82596
SRC_i82596 := $(COMMON) rtl/i82596/i82596_pkg.sv rtl/i82596/i82596_fifo.sv \
              rtl/i82596/i82596_tx.sv rtl/i82596/i82596_rx.sv rtl/i82596/i82596_cu.sv \
              rtl/i82596/i82596_ru.sv rtl/i82596/i82596.sv
# The 82596CA's bus cycle (HOLD/HLDA, ADS, RDY/BRDY, BLAST, BOFF, AHOLD,
# LOCK, parity) around the core, and the 132-pin PGA's pads.
BLOCKS += i82596_bus
PINS   += i82596_pins
SRC_i82596_bus  := $(SRC_i82596) rtl/i82596/i82596_bus.sv
SRC_i82596_pins := $(SRC_i82596_bus) rtl/i82596/i82596_pins.sv
# The 82586 and 32-bit segmented modes (SYSBUS M1:M0 = 00, 01): the same
# core, and a second bench that runs the commands in each mode, linear
# included, as the control.
BLOCKS += i82596_modes
SRC_i82596_modes := $(SRC_i82596)
TOP_i82596_modes := i82596
