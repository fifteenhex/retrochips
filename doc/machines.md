# Which machines use which part

A cross-reference from the parts in this repository to the machines
that carry them, and from the machines this project is likely to build
to the parts they need from here. "Have" means the part is in
retrochips with its full standard (or with the gaps its doc lists);
"queued" means it is being added; "candidate" means it is listed in
[roadmap.md](roadmap.md) and nobody has started it.

Sources: each part's doc (its "Machines" section), the machines'
developer notes and manuals where this VM has them, and the Linux and
NetBSD drivers that bind to the part on each machine. A machine listed
from a driver alone is marked "(driver)".

## Part to machines

| Part         | State | Machines                                                                                                                                            |
| ------------ | ----- | --------------------------------------------------------------------------------------------------------------------------------------------------- |
| 6522 VIA     | have  | every 68K Macintosh (discrete, or inside the IOSB and PrimeTime), Apple III, BBC Micro, VIC-20, Commodore 1541, Oric                                |
| Z85C30 SCC   | have  | Macintosh, Sun-3 and SPARCstation, NeXT, MVME147, Atari TT and Falcon, SGI Indigo                                                                   |
| NCR 53C96    | have  | Quadra 800 family (53C96); ESP family: SPARCstation and Sun-3/80 (53C90, driver `sun3x_esp.c`), DECstation 5000 and DEC 3000 (53C94), NeXT (53C90A) |
| MC146818     | have  | IBM PC/AT and compatibles, Atari TT and Falcon, Apollo DN (driver), DECstation (DS1287, compatible), Alpha                                          |
| Am7990 LANCE | have  | Sun-3 and Sun-4, DECstation 2100/3100, DEC 3000 (IOASIC), HP 9000/300 (98643), Amiga A2065, MVME147                                                 |
| NCR 53C710   | have  | MVME166/167/177, Amiga A4000T and A4091, Warp Engine                                                                                                |
| NS16550      | have  | IBM PC/AT and compatibles, Q40/Q60 (Super I/O), many workstations and single-board computers                                                        |
| 8042         | have  | IBM PC/AT and compatibles, DEC Alpha, later workstations with PS/2 ports                                                                            |
| Intel 82596  | have  | MVME162/166/167/177 (82596CA), HP 9000/700 (LASI), Apollo                                                                                           |
| WD33C93      | have  | Amiga A3000 and A2091, MVME147, SGI Indigo and Indy (WD33C93B)                                                                                      |
| MK48T02      | have  | MVME147, Sun-3/80; MK48T08 on MVME16x                                                                                                               |
| NCR 5380     | have  | Mac Plus/SE/II/IIci, Sun-3/50 and 3/60 (driver `sun3_scsi.c`), Atari TT and Falcon                                                                  |
| MC68901 MFP  | have  | Atari ST/STE/TT (two in the TT)/Falcon, Sharp X68000                                                                                                |
| YM2149       | have  | Atari ST/STE/TT/Falcon, MSX; AY-3-8910 in the ZX Spectrum 128 and Amstrad CPC                                                                       |
| MC6850 ACIA  | have  | Atari ST/STE/TT/Falcon (keyboard and MIDI), 6800/6809/68000 boards                                                                                  |
| MC6840 PTM   | have  | Apollo DN3000, DN3500 and DN4000 (DOMAIN Series 3000/4000 Technical Reference, §3.8; Linux `arch/m68k/apollo/config.c`)                             |
| Intel 82072  | have  | Sun-3/80, SPARCstation 1-era machines                                                                                                               |
| Intel 8259A  | have  | Apollo DN3000/DN3500/DN4000 (two, cascaded; DOMAIN 3000/4000 Technical Reference), IBM PC/AT and compatibles (two, driver)                          |
| WD1772       | have  | Atari ST/STE, Acorn Archimedes                                                                                                                      |
| TMS9914A     | have  | HP 9000/300 (internal HP-IB on the 340 and others, 98624 card)                                                                                      |
| SCN2681      | have  | Apollo DN3000 (one), DN4000 (two), DN3500 (two, from the brief), DN300/DN320/DN330, DN460/DN660, DSP80/DSP160                                       |
| OMTI 8621    | have  | Apollo DN3000, DN3500, DN4000 (Technical Reference 008778-03 ch. 5; the DN3000 and DN3500 boot PROMs); IBM PC/AT and compatibles                    |
| Intel 8237A  | have  | IBM PC/AT and compatibles (two, cascaded; driver `arch/x86/include/asm/dma.h`), Apollo DN3000/DN3500/DN4000 (two, as the AT)                        |
| SC-499       | have  | Apollo DN3000/DN3500/DN4000 (cartridge tape: AT I/O 0x200, IRQ5, DRQ1), IBM PC/XT/AT (an ISA card)                                                  |
| RP5C01A      | have  | Amiga 3000, 4000, 4000T (clock at `$DC0000`)                                                                                                        |
| MSM6242B     | have  | Amiga 2000, A501, A1200 (clock at `$DC0000`)                                                                                                        |

## Machine to parts

The machine repositories that exist or are planned, and what each takes
from here. Custom chips (Apple's IOSB, Commodore's Agnus, Motorola's
PCC and VMEchip2, Sun's and Atari's glue) stay in the machine's own
repository.

| Machine                     | Repository        | From retrochips                                                                                                                                                                                                           |
| --------------------------- | ----------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Quadra 800 family           | macchips (in use) | 6522 (twice, one inside the IOSB as `HAS_TIMERS=0`), Z85C30, 53C96 with the held-access window, the SCSI target                                                                                                           |
| MVME147                     | mvmechips         | Z85C30 (two), Am7990, WD33C93, MK48T02                                                                                                                                                                                    |
| MVME166/167/177             | smol68k (MVME167) | 53C710, 82596, MK48T08, CD2401; VMEchip2 and the PCCchip2 are not here                                                                                                                                                    |
| Atari TT and Falcon         | atarichips        | MC68901 (two in the TT), YM2149, MC6850 (two), 5380, Z85C30, MC146818, WD1772 (the TT; the Falcon has a compatible controller in its own ASIC)                                                                            |
| Apollo DN3000/DN3500/DN4000 | apollochips       | SCN2681 (one in the DN3000, two in the DN3500 and DN4000), MC6840, MC146818, 8259A (two, cascaded, 8086-mode vectors), 8237A (two), the OMTI 8621 and SC-499 boards (Technical Reference 008778-03; the DN3500 boot PROM) |
| Sun-3/80                    | sunchips          | Am7990, the ESP (a 53C90: Linux binds `sun3x_esp.c`, not the 5380 driver), Z85C30 (two), MK48T02, 82072                                                                                                                   |
| Amiga 3000                  | amigachips        | WD33C93 (with the Super DMAC, which is Commodore's), RP5C01A                                                                                                                                                              |
| Amiga 4000T, A4091          | amigachips        | 53C710, RP5C01A (the 4000T)                                                                                                                                                                                               |
| Amiga A2065                 | amigachips        | Am7990                                                                                                                                                                                                                    |
| Q40/Q60                     | (future)          | 16550 (in its Super I/O); its clock is an M48T02-style part, not an MC146818                                                                                                                                              |
| IBM PC/AT-class             | (future)          | MC146818, 16550, 8042                                                                                                                                                                                                     |
| HP 9000/340                 | hpchips           | TMS9914A (the internal HP-IB), MC6840, NS16550 (as the 98644's 8250)                                                                                                                                                      |

**A correction to the queue as briefed**: the Sun-3/80 is listed there
as a 5380 machine. Linux says otherwise -- the Sun-3/80 and 3/460
(`sun3x`) bind `drivers/scsi/sun3x_esp.c`, an ESP, and only the VME
Sun-3s (3/50, 3/60, `sun3_scsi.c`) have a 5380. The 53C90 is the first of
the family this repository's 53C96 belongs to; building the 53C96 core
as a 53C90 (no configuration registers 2 and 3, no 16-bit DMA) is a
parameter not yet written. Its clock is the Mostek part Linux calls
`mostek_dt` (`arch/m68k/sun3x/time.c`), and its floppy the 82072
(`asm/sun3xflop.h`), as briefed.

macchips is the only consumer so far; [consumers.md](consumers.md) says
how a machine repository takes these parts in.

<!-- SPDX-License-Identifier: GPL-2.0-or-later -->
