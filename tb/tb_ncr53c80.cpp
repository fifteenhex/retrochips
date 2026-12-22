// tb_ncr53c80.cpp - tb_ncr5380.cpp against the core built as the CMOS
// 53C80 (NCR53C80 = 1), with that part's expectations where the two
// differ (SP-1051 Appendix A5, p. 54).
//     make check-ncr53c80
// SPDX-License-Identifier: GPL-2.0-or-later
#define C80 1
#include "tb_ncr5380.cpp"
