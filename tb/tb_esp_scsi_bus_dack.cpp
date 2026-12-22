// tb_esp_scsi_bus_dack.cpp - tb_esp_scsi_bus.cpp with the bus built with
// PDMA = 0: every DMA transfer goes through the 53C96's own DMA port
// (dack, dack_ok, dack_dout) driven from here, not through the window.
// The tests and their expectations are those of tb_esp_scsi_bus.cpp.
//
//     make check-esp_scsi_bus_dack
//
// SPDX-License-Identifier: GPL-2.0-or-later
#define ESP_DACK 1
#include "tb_esp_scsi_bus.cpp"
