# ncr53c710.mk - the NCR 53C710 (rtl/ncr53c710/ncr53c710.sv) as
# retrochips_ncr53c710.h: the chip alone, and the chip with the RTL SCSI
# target on one bus.
# SPDX-License-Identifier: GPL-2.0-or-later
MODELS += ncr53c710 ncr53c710_scsi_bus
SHIMS  += ncr53c710
TESTS  += test_ncr53c710
SRC_ncr53c710 := $(RTL)/common/rc_sync.sv $(RTL)/ncr53c710/ncr53c710.sv
TOP_ncr53c710 := ncr53c710
PAR_ncr53c710 :=
SRC_ncr53c710_scsi_bus := $(SRC_ncr53c710) $(RTL)/scsi/scsi_target.sv \
                          $(RTL)/ncr53c710/ncr53c710_scsi_bus.sv
TOP_ncr53c710_scsi_bus := ncr53c710_scsi_bus
PAR_ncr53c710_scsi_bus :=
