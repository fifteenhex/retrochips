# Intel 82596 LAN coprocessor. SPDX-License-Identifier: GPL-2.0-or-later
BLOCKS += i82596
SRC_i82596 := $(COMMON) rtl/i82596/i82596_pkg.sv rtl/i82596/i82596_fifo.sv \
              rtl/i82596/i82596_tx.sv rtl/i82596/i82596_rx.sv rtl/i82596/i82596_cu.sv \
              rtl/i82596/i82596_ru.sv rtl/i82596/i82596.sv
