# A SCSI target (a disk's controller, not a catalogue chip): the device at
# the other end of the cable for every SCSI controller's testbench.
# SPDX-License-Identifier: GPL-2.0-or-later
LINT_ONLY += scsi_target
AREA_ONLY += scsi_target
SRC_scsi_target := $(COMMON) rtl/scsi/scsi_target.sv
