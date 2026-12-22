# YM2149 / AY-3-8910 sound generator. SPDX-License-Identifier: GPL-2.0-or-later
BLOCKS    += ym2149 ym2149_bus ym2149_ay
PINS      += ym2149_pins
SRC_ym2149      := rtl/ym2149/ym2149.sv
SRC_ym2149_ay   := $(SRC_ym2149)
TOP_ym2149_ay   := ym2149
PARAMS_ym2149_ay := -GAY=1
SRC_ym2149_bus  := $(SRC_ym2149) rtl/ym2149/ym2149_bus.sv
SRC_ym2149_pins := $(SRC_ym2149_bus) rtl/ym2149/ym2149_pins.sv
