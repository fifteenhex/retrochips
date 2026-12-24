# Fujitsu MB87030 SPC, the SCSI chip of HP's 98265A (9000/300).
# SPDX-License-Identifier: GPL-2.0-or-later
LINT_ONLY += mb87030
SRC_mb87030 := $(COMMON) rtl/mb87030/mb87030.sv
# The chip and rtl/scsi/scsi_target.sv on one SCSI bus, its bench playing
# the HP 340 boot ROM's and NetBSD's sequences against a disk.
BLOCKS += mb87030_scsi_bus
SRC_mb87030_scsi_bus := $(SRC_mb87030) rtl/scsi/scsi_target.sv rtl/mb87030/mb87030_scsi_bus.sv
