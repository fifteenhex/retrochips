# CL-CD2401 four-channel serial controller. SPDX-License-Identifier: GPL-2.0-or-later
BLOCKS += cd2401 cd2401_bus
PINS   += cd2401_pins
SRC_cd2401      := $(COMMON) rtl/cd2401/cd2401_chan.sv rtl/cd2401/cd2401.sv
SRC_cd2401_bus  := $(SRC_cd2401) rtl/cd2401/cd2401_bus.sv
SRC_cd2401_pins := $(SRC_cd2401_bus) rtl/cd2401/cd2401_pins.sv
