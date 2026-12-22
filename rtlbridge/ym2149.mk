# ym2149.mk - the YM2149 sound generator (rtl/ym2149/ym2149.sv) as
# retrochips_ym2149.h, built twice: as the YM2149 and as the AY-3-8910.
# SPDX-License-Identifier: GPL-2.0-or-later
MODELS += ym2149 ym2149_ay
SHIMS  += ym2149
TESTS  += test_ym2149
SRC_ym2149    := $(RTL)/ym2149/ym2149.sv
TOP_ym2149    := ym2149
PAR_ym2149    :=
SRC_ym2149_ay := $(RTL)/ym2149/ym2149.sv
TOP_ym2149_ay := ym2149
PAR_ym2149_ay := -GAY=1
