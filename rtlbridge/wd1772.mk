# wd1772.mk - the WD1772 floppy disk controller (rtl/wd1772/wd1772.sv) as
# retrochips_wd1772.h, built twice: as the WD1772 and as the WD1770, with
# the drives that serve sector images in the shim.
# SPDX-License-Identifier: GPL-2.0-or-later
MODELS += wd1772 wd1770
SHIMS  += wd1772
TESTS  += test_wd1772
SRC_wd1772 := $(RTL)/common/rc_sync.sv $(RTL)/wd1772/wd1772.sv
TOP_wd1772 := wd1772
PAR_wd1772 := -GWD1770=0
SRC_wd1770 := $(SRC_wd1772)
TOP_wd1770 := wd1772
PAR_wd1770 := -GWD1770=1
