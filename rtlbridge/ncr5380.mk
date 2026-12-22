# ncr5380.mk - the NCR 5380 with a SCSI target on its bus
# (rtl/ncr5380/ncr5380_scsi_bus.sv) as retrochips_ncr5380.h. Built twice:
# as the NMOS 5380 and as the CMOS 53C80 (NCR53C80=1).
# SPDX-License-Identifier: GPL-2.0-or-later
MODELS += ncr5380_n ncr5380_c
SHIMS  += ncr5380
TESTS  += test_ncr5380
SRC_ncr5380_n := $(RTL)/common/rc_sync.sv $(RTL)/ncr5380/ncr5380.sv \
                 $(RTL)/scsi/scsi_target.sv $(RTL)/ncr5380/ncr5380_scsi_bus.sv
TOP_ncr5380_n := ncr5380_scsi_bus
PAR_ncr5380_n := -GNCR53C80=0
SRC_ncr5380_c := $(SRC_ncr5380_n)
TOP_ncr5380_c := ncr5380_scsi_bus
PAR_ncr5380_c := -GNCR53C80=1
