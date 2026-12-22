// tb_esp53c96_mode0.cpp - tb_esp53c90.cpp with the core built as the
// 53C94/95/96 (REGSET = 2) strapped for mode 0, a single eight-bit bus
// for registers and DMA (53C96 table 5), which esp53c90_bus.sv's pins
// carry. The same tests, answered from the 53C96 data sheet: the other
// side of every difference the 53C90 builds are checked for.
//
//     make check-esp53c96_mode0
//
// SPDX-License-Identifier: GPL-2.0-or-later
#define ESP_REGSET 2
#include "tb_esp53c90.cpp"
