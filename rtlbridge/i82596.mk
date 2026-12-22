# i82596.mk - the Intel 82596 LAN coprocessor (rtl/i82596/i82596.sv) as
# retrochips_i82596.h: memory through host callbacks, frames in and out.
# SPDX-License-Identifier: GPL-2.0-or-later
MODELS += i82596
SHIMS  += i82596
TESTS  += test_i82596
SRC_i82596 := $(RTL)/common/rc_sync.sv $(RTL)/i82596/i82596_pkg.sv \
              $(RTL)/i82596/i82596_fifo.sv $(RTL)/i82596/i82596_tx.sv \
              $(RTL)/i82596/i82596_rx.sv $(RTL)/i82596/i82596_cu.sv \
              $(RTL)/i82596/i82596_ru.sv $(RTL)/i82596/i82596.sv
TOP_i82596 := i82596
PAR_i82596 :=
