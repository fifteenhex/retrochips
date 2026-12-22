# esp.mk - the NCR 53C96 with a SCSI target on its bus
# (rtl/esp53c96/esp53c96_scsi_bus.sv) as retrochips_esp.h. Built twice: with the
# held-access window in front of the DMA port (PDMA=1, as on a Quadra)
# and with the DMA port bare (PDMA=0, for a DMA controller); and twice
# more as the 53C90 and the 53C90A/B (REGSET 0 and 1), whose DMA port is
# eight bits wide (DMA16=0), bare.
# SPDX-License-Identifier: GPL-2.0-or-later
MODELS += esp_win esp_dack esp_c90 esp_c90a
SHIMS  += esp
TESTS  += test_esp
SRC_esp_win  := $(RTL)/common/rc_sync.sv $(RTL)/esp53c96/esp53c96.sv \
                $(RTL)/esp53c96/esp53c96_pdma.sv $(RTL)/scsi/scsi_target.sv \
                $(RTL)/esp53c96/esp53c96_scsi_bus.sv
TOP_esp_win  := esp53c96_scsi_bus
PAR_esp_win  := -GPDMA=1
SRC_esp_dack := $(SRC_esp_win)
TOP_esp_dack := esp53c96_scsi_bus
PAR_esp_dack := -GPDMA=0
SRC_esp_c90  := $(SRC_esp_win)
TOP_esp_c90  := esp53c96_scsi_bus
PAR_esp_c90  := -GPDMA=0 -GREGSET=0 -GDMA16=0
SRC_esp_c90a := $(SRC_esp_win)
TOP_esp_c90a := esp53c96_scsi_bus
PAR_esp_c90a := -GPDMA=0 -GREGSET=1 -GDMA16=0
