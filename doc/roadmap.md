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

| Part                         | Function                         | Machines                                                                                                  | Brief     | Status                     |
| ---------------------------- | -------------------------------- | --------------------------------------------------------------------------------------------------------- | --------- | -------------------------- |
| 6522 VIA                     | ports, timers, shift register    | every 68K Mac (discrete or in the IOSB/PrimeTime), Apple III, BBC Micro, VIC-20, Commodore 1541, Oric     | moved     | core, pads, pinout         |
| Z85C30 / Z8530 SCC           | two-channel serial               | Mac, Sun-3 and SPARCstation, NeXT, MVME147, Atari TT and Falcon, SGI Indigo                               | moved     | core (async), no pinout    |
| NCR 53C96 / 53C94 / 53C90    | SCSI controller (ESP)            | Quadra 800 family (53C96), SPARCstation (53C90), DECstation 5000 and DEC 3000 (53C94), NeXT (53C90A)      | moved     | core (initiator)           |
| MC146818 (and DS1287)        | real-time clock and CMOS RAM     | IBM PC/AT and compatibles, Atari TT and Falcon, Apollo DN, DECstation (DS1287), Alpha                     | yes       | in progress                |
| Am7990 LANCE (and Am79C90)   | Ethernet controller, bus master  | Sun-3, Sun-4, DECstation 2100/3100, DEC 3000 (IOASIC), HP 9000/300 (98643), Amiga A2065, MVME147          | yes       | in progress                |
| NCR 53C710                   | SCSI I/O processor (SCRIPTS)     | MVME166/167/177, Amiga A4000T and A4091, Warp Engine                                                      | yes       | in progress                |
| Intel 82596                  | Ethernet coprocessor, bus master | MVME162/166/167/177 (82596CA), HP 9000/700 (LASI), Apollo                                                 | yes       | not started                |
| NS16550 / PC16550D           | UART with FIFOs                  | IBM PC/AT and compatibles, Q40/Q60 (its Super I/O), many workstations                                     | yes       | in progress                |
| 8042 (UPI-41) keyboard ctrl  | PS/2 keyboard and mouse          | IBM PC/AT and compatibles, Alpha, many later workstations                                                 | yes       | not started                |
| MC68681 / SCN68681 DUART     | two-channel serial, timer        | many 68K single-board computers (Motorola's earlier MVME boards among them)                               | no        | candidate                  |
| MC68901 MFP                  | timers, interrupts, USART        | Atari ST/TT/Falcon, Sharp X68000                                                                          | no        | candidate                  |
| NCR 5380 / 53C80             | SCSI controller (no DMA engine)  | Mac Plus/SE/II/IIci, Sun-3/50 and 3/60, Atari TT, many SCSI cards                                         | no        | candidate                  |
| WD33C93 SBIC                 | SCSI controller                  | Amiga A3000 and A2091, SGI Indigo/Indy, MVME147                                                           | no        | candidate                  |
| DP83932 SONIC                | Ethernet controller, bus master  | Quadra 700/900/950 and 800 family, MIPS Magnum (Jazz)                                                     | no        | candidate                  |
| MK48T02 / M48T08 timekeeper  | clock in battery SRAM            | MVME147/16x, Q40/Q60 (Linux `q40_master.h`)                                                               | no        | candidate                  |
| 82077 / 82078 FDC            | floppy controller                | PC/AT, Q40 Super I/O, SPARCstation, Alpha                                                                 | no        | candidate                  |
| WD1772 FDC                   | floppy controller                | Atari ST, Acorn Archimedes                                                                                | no        | candidate                  |
| 8259 PIC, 8254 PIT, 8237 DMA | the PC/AT's core logic           | IBM PC/AT and compatibles, Q40 ISA side                                                                   | no        | candidate                  |
| CD2401 / CL-CD2400           | four-channel serial              | MVME167/177                                                                                               | no        | candidate                  |
| MC68230 PI/T                 | parallel port and timer          | Motorola's earlier MVME boards, many 68K single-board computers                                           | no        | candidate                  |
| CL-GD5446                    | VGA GUI controller with BitBLT   | Village Tronic Picasso IV (Amiga, Zorro II/III: the bridge is amigachips `picasso4`), many 1996 PCI cards | RTG brief | core, pads, pinout, bridge |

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

The brief's six, in its order: the MC146818, the LANCE, the 53C710, the
82596, the 16550 and the 8042, done properly one at a time rather than
all at once. Then the parts that the next machines need most: the
MC68681 and MK48T08 for the MVME boards, the 5380 for the earlier Macs.

## Moved parts: what is left

* **The 53C96's DMA port is the Quadra IOSB's pseudo-DMA window**, not
  the chip's own DREQ/DACK interface. It came from macchips that way.
  The catalogue part should present DREQ, /DACK and the DMA data bus,
  and macchips should put the pseudo-DMA in front of it on its own
  side. Kept as it is for now so that macchips' testbenches and
  mutation counts did not change in the move.
* The Z85C30 and the 53C96 have no extracted pin table and no pad
  layer yet (see each doc).
