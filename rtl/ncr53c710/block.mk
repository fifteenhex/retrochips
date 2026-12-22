# NCR 53C710 SCSI I/O processor: the core (linted and measured alone),
# and the core with rtl/scsi/scsi_target.sv on one SCSI bus (simulated).
# SPDX-License-Identifier: GPL-2.0-or-later
LINT_ONLY += ncr53c710
AREA_ONLY += ncr53c710
BLOCKS    += ncr53c710_scsi_bus
SRC_ncr53c710          := $(COMMON) rtl/ncr53c710/ncr53c710.sv
SRC_ncr53c710_scsi_bus := $(SRC_ncr53c710) rtl/scsi/scsi_target.sv \
                          rtl/ncr53c710/ncr53c710_scsi_bus.sv
PARAMS_ncr53c710_scsi_bus := -GSTO_TICKS=4000
# The core behind its Bus Mode 1 host bus, and the 160-pin pads.
BLOCKS += ncr53c710_bus
PINS   += ncr53c710_pins
SRC_ncr53c710_bus  := $(SRC_ncr53c710) rtl/ncr53c710/ncr53c710_bus.sv
SRC_ncr53c710_pins := $(SRC_ncr53c710_bus) rtl/ncr53c710/ncr53c710_pins.sv
PARAMS_ncr53c710_bus := -GSTO_TICKS=4000
