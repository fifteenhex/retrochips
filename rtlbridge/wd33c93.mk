# wd33c93.mk - the WD33C93 with a SCSI target on its bus
# (rtl/wd33c93/wd33c93_scsi_bus.sv) as retrochips_wd33c93.h. Built twice:
# as a WD33C93A and as a WD33C93B, both on an indirect (A0) bus, which is
# how the A3000, A2091, MVME147 and SGI boards wire it.
# SPDX-License-Identifier: GPL-2.0-or-later
MODELS += wd33c93a wd33c93b
SHIMS  += wd33c93
TESTS  += test_wd33c93
SRC_wd33c93a := $(RTL)/common/rc_sync.sv $(RTL)/wd33c93/wd33c93.sv \
                $(RTL)/scsi/scsi_target.sv $(RTL)/wd33c93/wd33c93_scsi_bus.sv
TOP_wd33c93a := wd33c93_scsi_bus
PAR_wd33c93a := -GWD33C93B=0
SRC_wd33c93b := $(SRC_wd33c93a)
TOP_wd33c93b := wd33c93_scsi_bus
PAR_wd33c93b := -GWD33C93B=1
