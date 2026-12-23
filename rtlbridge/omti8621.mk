# omti8621.mk - the OMTI 8621's fixed-disk host interface
# (rtl/omti8621/omti8621.sv) as retrochips_omti8621.h, its controller side
# served by host callbacks.
# SPDX-License-Identifier: GPL-2.0-or-later
MODELS += omti8621
SHIMS  += omti8621
TESTS  += test_omti8621
SRC_omti8621 := $(RTL)/omti8621/omti8621.sv
TOP_omti8621 := omti8621
PAR_omti8621 :=
