// tb_mk48t08.cpp - the MK48T08 build of the MK48T02 core (ABITS = 13,
// no kick start bit, 256-cycle calibration steps): the same testbench
// with the MK48T08's addresses and constants ([T08] = SGS-Thomson
// MK48T08(B) data sheet, June 1988, p. 7 Figure 6 and p. 8).
//
//     make check-mk48t08
//
// SPDX-License-Identifier: GPL-2.0-or-later
#define MK48T08 1
#include "tb_mk48t02.cpp"
