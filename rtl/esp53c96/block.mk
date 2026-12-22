# NCR 53C96 ESP, alone and on a SCSI bus with rtl/scsi/scsi_target.sv.
# SPDX-License-Identifier: GPL-2.0-or-later
BLOCKS += esp53c96 esp_scsi_bus
SRC_esp53c96     := $(COMMON) rtl/esp53c96/esp53c96.sv
SRC_esp_scsi_bus := $(COMMON) rtl/esp53c96/esp53c96.sv rtl/scsi/scsi_target.sv \
                    rtl/esp53c96/esp_scsi_bus.sv
