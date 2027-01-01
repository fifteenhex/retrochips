// tb_wd33c93_scsi_bus_slow.cpp - tb_wd33c93_scsi_bus.cpp against a target
// that takes its time before the first REQ (SEL_REQ_DLY = 385 ticks, 5 us
// at 77 MHz, like a microcontroller target): every driver sequence still
// works, and the race sweep's window moves out by that much.
// SPDX-License-Identifier: GPL-2.0-or-later
#define SLOW_REQ 1
#include "tb_wd33c93_scsi_bus.cpp"
