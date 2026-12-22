# gd5446.mk - the CL-GD5446 (rtl/gd5446/gd5446.sv) as retrochips_gd5446.h.
# The register state retrochips_gd5446_render() reads is marked
# public_flat_rd in the RTL; nothing else is public.
# SPDX-License-Identifier: GPL-2.0-or-later
MODELS += gd5446
SHIMS  += gd5446
TESTS  += test_gd5446
SRC_gd5446 := $(RTL)/gd5446/gd5446_blt.sv $(RTL)/gd5446/gd5446_scan.sv $(RTL)/gd5446/gd5446.sv
TOP_gd5446 := gd5446
PAR_gd5446 :=
