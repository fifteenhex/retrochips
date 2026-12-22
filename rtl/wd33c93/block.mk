# Western Digital WD33C93A / WD33C93B SCSI Bus Interface Controller.
#
# wd33c93 is the A on an indirect (A0) bus; wd33c93b the same core built
# as a B with a multiplexed bus (ALE), its bench tb_wd33c93.cpp with WD_B.
# SPDX-License-Identifier: GPL-2.0-or-later
BLOCKS += wd33c93 wd33c93b
SRC_wd33c93     := $(COMMON) rtl/wd33c93/wd33c93.sv
SRC_wd33c93b    := $(SRC_wd33c93)
TOP_wd33c93b    := wd33c93
PARAMS_wd33c93b := -GWD33C93B=1 -GMUXBUS=1
