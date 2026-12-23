// tb_esp53c96_seqlive.cpp - the 53C96 bench (tb_esp53c96.cpp) against the
// core built SEQ_LIVE = 1: every check of the default build, and the
// sequence step counting while a selection runs (test_seq_running).
//
//     make check-esp53c96_seqlive
//
// SPDX-License-Identifier: GPL-2.0-or-later
#define ESP_SEQ_LIVE 1
#include "tb_esp53c96.cpp"
