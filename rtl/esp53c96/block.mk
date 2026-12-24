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
# The same bench against the core built SEQ_LIVE = 1 (the sequence step
# counting while a selection runs; the Quadra 700 build's).
BLOCKS += esp53c96_seqlive
SRC_esp53c96_seqlive    := $(SRC_esp53c96)
TOP_esp53c96_seqlive    := esp53c96_tb_top
PARAMS_esp53c96_seqlive := -GSEQ_LIVE=1
SRC_esp53c96_scsi_bus := $(COMMON) rtl/esp53c96/esp53c96.sv rtl/esp53c96/esp53c96_pdma.sv \
                         rtl/scsi/scsi_target.sv rtl/esp53c96/esp53c96_scsi_bus.sv
SRC_esp_scsi_bus  := $(SRC_esp53c96_scsi_bus) rtl/esp53c96/esp_scsi_bus.sv
# The same bus with the chip's DMA port driven directly (PDMA = 0); its
# bench is tb_esp_scsi_bus.cpp built with ESP_DACK.
BLOCKS += esp_scsi_bus_dack
SRC_esp_scsi_bus_dack    := $(SRC_esp53c96_scsi_bus)
TOP_esp_scsi_bus_dack    := esp53c96_scsi_bus
PARAMS_esp_scsi_bus_dack := -GPDMA=0

# The same core as the NCR 53C90 (REGSET = 0) and 53C90A/B (REGSET = 1)
# on the 53C90's own pins (esp53c90_bus.sv: one eight-bit bus for the
# registers and DMA, DACK/ one byte per cycle, RESETO), with a scsi_target
# on the SCSI bus (tb/esp53c90_tb_top.sv); and the 53C96 strapped for
# mode 0, an eight-bit single bus, which the same pins carry (REGSET = 2).
# One bench, tb_esp53c90.cpp, with each part's answers; `make area`
# measures the chip with its bus layer.
BLOCKS += esp53c90 esp53c90a esp53c96_mode0
PINS   += esp53c90_pins
SRC_esp53c90 := $(COMMON) rtl/esp53c96/esp53c96.sv rtl/esp53c96/esp53c90_bus.sv \
                rtl/scsi/scsi_target.sv tb/esp53c90_tb_top.sv
TOP_esp53c90      := esp53c90_tb_top
AREA_TOP_esp53c90 := esp53c90_bus
SRC_esp53c90a          := $(SRC_esp53c90)
TOP_esp53c90a          := esp53c90_tb_top
AREA_TOP_esp53c90a     := esp53c90_bus
PARAMS_esp53c90a       := -GREGSET=1
SRC_esp53c96_mode0     := $(SRC_esp53c90)
TOP_esp53c96_mode0     := esp53c90_tb_top
AREA_TOP_esp53c96_mode0 := esp53c90_bus
PARAMS_esp53c96_mode0  := -GREGSET=2
SRC_esp53c90_pins := $(COMMON) rtl/esp53c96/esp53c96.sv rtl/esp53c96/esp53c90_bus.sv \
                     rtl/esp53c96/esp53c90_pins.sv
