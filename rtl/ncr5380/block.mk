# NCR 5380 / 53C80 SCSI interface chip. SPDX-License-Identifier: GPL-2.0-or-later
#
# ncr53c80 is the same core built as the CMOS 53C80 (Last Byte Sent, no
# ACK after EOP in initiator receive), tested by tb_ncr53c80.cpp, which
# is tb_ncr5380.cpp with that part's expectations.
BLOCKS += ncr5380 ncr53c80
SRC_ncr5380     := $(COMMON) rtl/ncr5380/ncr5380.sv
SRC_ncr53c80    := $(SRC_ncr5380)
TOP_ncr53c80    := ncr5380
PARAMS_ncr53c80 := -GNCR53C80=1
