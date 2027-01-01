# Western Digital WD33C93A / WD33C93B SCSI Bus Interface Controller.
#
# wd33c93 is the A on an indirect (A0) bus; wd33c93b the same core built
# as a B with a multiplexed bus (ALE), its bench tb_wd33c93.cpp with WD_B.
# SPDX-License-Identifier: GPL-2.0-or-later
BLOCKS += wd33c93 wd33c93b
SRC_wd33c93     := $(COMMON) rtl/wd33c93/wd33c93.sv
SRC_wd33c93b    := $(SRC_wd33c93)
TOP_wd33c93b    := wd33c93
PARAMS_wd33c93b := -GWD33C93B=1 -GMUXBUS=1 -GMICROCODE=90
# The chip and rtl/scsi/scsi_target.sv on one SCSI bus (what the C bridge
# builds), its bench playing Linux's driver against a disk.
BLOCKS += wd33c93_scsi_bus
SRC_wd33c93_scsi_bus := $(SRC_wd33c93) rtl/scsi/scsi_target.sv rtl/wd33c93/wd33c93_scsi_bus.sv
# The same bench against a target with 5 us of latency before its first REQ.
BLOCKS += wd33c93_scsi_bus_slow
SRC_wd33c93_scsi_bus_slow    := $(SRC_wd33c93_scsi_bus)
TOP_wd33c93_scsi_bus_slow    := wd33c93_scsi_bus
PARAMS_wd33c93_scsi_bus_slow := -GSEL_REQ_DLY=385
# The host-side bus cycle: /CS /RE /WE A0 ALE /DACK /DRQ /MR and CLK as pins.
BLOCKS += wd33c93_bus
SRC_wd33c93_bus := $(SRC_wd33c93) rtl/wd33c93/wd33c93_bus.sv
# The 40-pin DIP's pads: linted, not simulated.
PINS += wd33c93_pins
SRC_wd33c93_pins := $(SRC_wd33c93_bus) rtl/wd33c93/wd33c93_pins.sv
# The same bus cycle with ALE in use (direct addressing).
BLOCKS += wd33c93_bus_ale
SRC_wd33c93_bus_ale    := $(SRC_wd33c93_bus)
TOP_wd33c93_bus_ale    := wd33c93_bus
PARAMS_wd33c93_bus_ale := -GMUXBUS=1
