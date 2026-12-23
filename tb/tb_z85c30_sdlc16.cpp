// tb_z85c30_sdlc16.cpp - tb_z85c30 against a build with SYNC_CELL = 16,
// the synchronous transmitter's bit cell the SE/30 build uses (the
// FM-mode DPLL's 16 RTxC cycles: LocalTalk's 230.4 kbit/s).
//
//     make check-z85c30_sdlc16
//
// Every check of tb_z85c30 runs; test_sync_min's timing scales with the
// cell, and the asynchronous ones show the cell does not reach them.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#define SYNC_CELL 16
#include "tb_z85c30.cpp"
