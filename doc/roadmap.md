# Roadmap

Which catalogue parts belong here, which machines use each, and how far
each has got.

## What counts as a catalogue part

A part with a data sheet that a board designer could buy, used by more
than one machine family. Apple's IOSB, Commodore's Agnus, Motorola's
VMEchip2 are custom to one family and stay in that machine's
repository. Where a family built a standard part into its own ASIC (the
Quadra's VIA2 inside the IOSB, the DEC IOASIC's LANCE port), the part is
here and the ASIC instantiates it.

## Candidate parts

"Machines" lists the ones this project is likely to build, from their
developer notes and from the Linux and NetBSD drivers that bind to the
part on each; it is not exhaustive. "Brief" marks the parts Daniel
named on 22 Dec 2026.

| Part                           | Function                         | Machines                                                                                                          | Asked for    | Status                                                                                                          |
| ------------------------------ | -------------------------------- | ----------------------------------------------------------------------------------------------------------------- | ------------ | --------------------------------------------------------------------------------------------------------------- |
| 6522 VIA                       | ports, timers, shift register    | every 68K Mac (discrete or in the IOSB/PrimeTime), Apple III, BBC Micro, VIC-20, Commodore 1541, Oric             | moved        | core, bus, pads, pinout, bridge                                                                                 |
| Z85C30 / Z8530 SCC             | two-channel serial               | Mac, Sun-3 and SPARCstation, NeXT, MVME147, Atari TT and Falcon, SGI Indigo                                       | moved        | core (async), bus, pads, pinout (DIP), bridge                                                                   |
| NCR 53C96 / 53C94 / 53C90      | SCSI controller (ESP)            | Quadra 800 family (53C96), SPARCstation and Sun-3/80 (53C90), DECstation 5000 and DEC 3000 (53C94), NeXT (53C90A) | moved        | core (initiator), DMA port, window, bridge; 60 of 100 pins; 53C90 and 53C90A/B builds with bus, PLCC pads, pins |
| MC146818 (and DS1287)          | real-time clock and CMOS RAM     | IBM PC/AT and compatibles, Atari TT and Falcon, Apollo DN, DECstation (DS1287), Alpha                             | first round  | core, bus, pads, pinout, bridge                                                                                 |
| Am7990 LANCE (and Am79C90)     | Ethernet controller, bus master  | Sun-3, Sun-4, DECstation 2100/3100, DEC 3000 (IOASIC), HP 9000/300 (98643), Amiga A2065, MVME147                  | first round  | core, bus cycle, pads, pinout, bridge                                                                           |
| NCR 53C710                     | SCSI I/O processor (SCRIPTS)     | MVME166/167/177, Amiga A4000T and A4091, Warp Engine                                                              | first round  | core (async initiator), Bus Mode 1, pads, pinout, bridge                                                        |
| Intel 82596                    | Ethernet coprocessor, bus master | MVME162/166/167/177 (82596CA), HP 9000/700 (LASI), Apollo                                                         | first round  | core (linear mode), bus, pads, pinout (PGA), bridge                                                             |
| NS16550 / PC16550D             | UART with FIFOs                  | IBM PC/AT and compatibles, Q40/Q60 (its Super I/O), many workstations                                             | first round  | core, bus, pads, pinout, bridge                                                                                 |
| 8042 (UPI-41/42) keyboard ctrl | PS/2 keyboard and mouse          | IBM PC/AT and compatibles, Alpha, many later workstations                                                         | first round  | core (PS/2 Type 1 behaviour), bus, pads, pinout, bridge                                                         |
| WD33C93 SBIC                   | SCSI controller                  | Amiga A3000 and A2091, MVME147, SGI Indigo/Indy                                                                   | second round | core (initiator, asynchronous), bus, pads, pinout, bridge                                                       |
| MK48T02 / MK48T08 timekeeper   | clock in battery SRAM            | MVME147, Sun-3/80, Q40/Q60, MVME16x (MK48T08)                                                                     | second round | core, bus, pads, pinout, bridge                                                                                 |
| NCR 5380 / 53C80               | SCSI controller (no DMA engine)  | Mac Plus/SE/II/IIci, Sun-3/50 and 3/60, Atari TT and Falcon, many SCSI cards                                      | second round | core, bus, pads, pinout (5380 DIP), bridge                                                                      |
| MC68901 MFP                    | timers, interrupts, USART        | Atari ST/STE/TT (two)/Falcon, Sharp X68000                                                                        | second round | core (sync USART partial), bus, pads, pinout, bridge                                                            |
| Intel 82072 FDC                | floppy controller                | Sun-3/80, SPARCstation 1-era machines                                                                             | second round | core (MFM; READ TRACK, FM: gaps), bus, pads, pinout, bridge                                                     |
| YM2149 / AY-3-8910 PSG         | sound generator, two I/O ports   | Atari ST/STE/TT/Falcon, MSX, ZX Spectrum 128, Amstrad CPC                                                         | second round | core, bus, pads, pinout, bridge                                                                                 |
| WD1772 FDC                     | floppy controller                | Atari ST/STE/TT, Acorn Archimedes                                                                                 | second round | core (WD1770 as a parameter), bus, pads, pinout, bridge                                                         |
| MC6850 ACIA                    | asynchronous serial              | Atari ST/STE/TT/Falcon (keyboard and MIDI), 6800/6809/68000 boards                                                | second round | core, bus, pads, pinout, bridge                                                                                 |
| MC6840 PTM                     | three 16-bit timers              | Apollo DN3000/DN3500/DN4000 (interval timer, IRQ0), 6800/6809 boards                                              | Apollo brief | core, bus, pads, pinout, bridge                                                                                 |
| CL-GD5446                      | VGA GUI controller with BitBLT   | Village Tronic Picasso IV (Amiga, Zorro II/III: the bridge is amigachips `picasso4`), many 1996 PCI cards         | RTG brief    | core, pads, pinout, bridge                                                                                      |
| TMS9914A GPIB controller       | IEEE-488 (HP-IB) controller      | HP 9000/300 (the 340's internal HP-IB, the 98624 card), many GPIB cards and instruments                           | HP 340 brief | core, bus, pads, pinout, bridge                                                                                 |
| MC68681 / SCN68681 DUART       | two-channel serial, timer        | many 68K single-board computers (Motorola's earlier MVME boards among them)                                       | no           | candidate                                                                                                       |
| DP83932 SONIC                  | Ethernet controller, bus master  | Quadra 700/900/950 and 800 family, MIPS Magnum (Jazz)                                                             | no           | candidate                                                                                                       |
| 82077 / 82078 FDC              | floppy controller                | PC/AT, Q40 Super I/O, SPARCstation, Alpha                                                                         | no           | candidate                                                                                                       |
| Intel 8259A PIC                | interrupt controller, cascadable | Apollo DN3000/DN3500/DN4000, IBM PC/AT and compatibles (driver), Q40 ISA side                                     | DN3500 brief | core, bus, pads, pinout, bridge                                                                                 |
| 8254 PIT, 8237 DMA             | the PC/AT's core logic           | IBM PC/AT and compatibles, Q40 ISA side                                                                           | no           | candidate                                                                                                       |
| Intel 8237A DMA                | four-channel DMA controller      | IBM PC/AT and compatibles (two, cascaded), Apollo DN3000/DN3500/DN4000 (two, as the AT), Q40 ISA side             | Apollo brief | core, cascade pair, bus, pads, pinout (DIP, from a scan), bridge                                                |
| 8259 PIC, 8254 PIT             | the PC/AT's core logic           | IBM PC/AT and compatibles, Q40 ISA side                                                                           | no           | candidate                                                                                                       |
| CD2401 / CL-CD2400             | four-channel serial              | MVME166/167/177/187                                                                                               | MVME167      | core (async), bus, pads, pinout (MQFP), bridge                                                                  |
| SCN2681 DUART                  | two-channel serial, timer, ports | Apollo DN3000 (one), DN4000 and DN3500 (two), DN300/DN460 family                                                  | Apollo brief | core, bus, pads, pinout (40-pin DIP), bridge                                                                    |
| SMS OMTI 8621 (a board)        | Winchester/floppy ctrl (AT bus)  | Apollo DN3000, DN3500, DN4000 (the DS4000's only one: Tech. Ref. 008778-03 p. 5-2); IBM PC/AT and compatibles     | Apollo brief | core (fixed-disk host interface; firmware as a controller-side port), bus, pads, bridge; floppy 765 (no bridge) |
| Archive SC-499 (board)         | QIC-02 cartridge tape controller | Apollo DN3000/DN3500/DN4000 (Domain/OS installs from its tape), IBM PC/XT/AT                                      | Apollo brief | host-interface core, AT-bus layer, J1 pads and pins, bridge                                                     |
| Ricoh RP5C01A RTC              | clock, alarm, 26 nibbles of RAM  | Amiga 3000, 4000, 4000T (`$DC0000`)                                                                               | Amiga RTCs   | core, host port (no pads, pinout, bridge)                                                                       |
| OKI MSM6242B RTC               | clock/calendar, HOLD/BUSY        | Amiga 2000, A501, A1200 (`$DC0000`)                                                                               | Amiga RTCs   | core, host port (no pads, pinout, bridge)                                                                       |
| MC68230 PI/T                   | parallel port and timer          | Motorola's earlier MVME boards, many 68K single-board computers                                                   | no           | candidate                                                                                                       |

"First round" is the brief of 22 Dec 2026; "second round" is the parts
the mvmechips, atarichips and sunchips machines and the A3000 need,
added the same day. [machines.md](machines.md) is the cross-reference
both ways.

### A correction to the brief

The brief lists the Q40 among the MC146818's users. Linux says
otherwise: `arch/m68k/q40/config.c` reads its clock through
`Q40_RTC_*`, eight byte registers counted down from 0xff021ffc with
READ and WRITE bits in a control register -- the register file of an
ST M48T02-style timekeeper, not the MC146818's indexed address/data
pair. Apollo (`arch/m68k/include/asm/apollohw.h`, `struct mc146818`),
the Atari TT and Falcon (`arch/m68k/atari/time.c`) and the Alpha do use
one. The Q40 needs the timekeeper (listed above as a candidate); its
16550s are in its Super I/O.

## Order

Done in the first round, in the brief's order: the MC146818, the LANCE,
the 53C710, the 82596, the 16550 and the 8042. Then, for the 68030
machines (MVME147, Atari TT/Falcon, Sun-3/80) and the A3000: the
WD33C93, the MK48T02, the 5380, the MC68901, the 82072, the YM2149, the
WD1772 and the MC6850, and a 53C90 build of the ESP for the Sun-3/80.
After those: the MC68681 for the other MVME boards (the CD2401 is done,
for the MVME167), the
82077 and the PC/AT core logic for the Q40 and PC-class machines.

## Moved parts: what is left

* **The 53C96** now has its own DMA port, with the Quadra's held-access
  window as a separate module; its pin table is 60 of 100 (two sides of
  the QFP have no text layer) and it has no pad layer.
* **The Z85C30**'s PLCC pin table is not extracted (the DIP is).

<!-- SPDX-License-Identifier: GPL-2.0-or-later -->
