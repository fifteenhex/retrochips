# NCR 53C96 ESP, alone and on a SCSI bus with rtl/scsi/scsi_target.sv.
#
# The chip's testbench drives it through esp53c96_pdma.sv, the held-access
# window in front of its DMA port (tb/esp53c96_tb_top.sv joins the two;
# that is how the bench was written, for the Quadra); `make area`
# measures the chip alone.
#
# SPDX-License-Identifier: GPL-2.0-or-later
BLOCKS    += esp53c96 esp_scsi_bus
LINT_ONLY += esp53c96_pdma
AREA_ONLY += esp53c96_pdma
SRC_esp53c96      := $(COMMON) rtl/esp53c96/esp53c96.sv rtl/esp53c96/esp53c96_pdma.sv \
                     tb/esp53c96_tb_top.sv
TOP_esp53c96      := esp53c96_tb_top
AREA_TOP_esp53c96 := esp53c96
SRC_esp53c96_pdma := rtl/esp53c96/esp53c96_pdma.sv
SRC_esp53c96_scsi_bus := $(COMMON) rtl/esp53c96/esp53c96.sv rtl/esp53c96/esp53c96_pdma.sv \
                         rtl/scsi/scsi_target.sv rtl/esp53c96/esp53c96_scsi_bus.sv
SRC_esp_scsi_bus  := $(SRC_esp53c96_scsi_bus) rtl/esp53c96/esp_scsi_bus.sv
# The same bus with the chip's DMA port driven directly (PDMA = 0); its
# bench is tb_esp_scsi_bus.cpp built with ESP_DACK.
BLOCKS += esp_scsi_bus_dack
SRC_esp_scsi_bus_dack    := $(SRC_esp53c96_scsi_bus)
TOP_esp_scsi_bus_dack    := esp53c96_scsi_bus
PARAMS_esp_scsi_bus_dack := -GPDMA=0
