# retrochips

SystemVerilog recreations of **catalogue chips** -- the parts anyone
could buy, which turn up in many retro machines -- so that the
per-machine repositories share one tested copy instead of each growing
its own. macchips (68040 Macintosh) takes its 6522, Z85C30 and 53C96
from here; amigachips, and the NeXT, Q40 and MVME167 work to come, are
the other intended users.

It follows amigachips' and macchips' method: for every part a tested
synchronous core, a pad layer with the real drive types, the pin
numbering **extracted** from a data sheet rather than typed, a
testbench whose every expectation comes from the document, a mutation
suite that proves the testbench can fail, a C model an emulator can
link (`rtlbridge/`), and a doc that keeps gaps (missing behaviour) apart
from unverified facts (modelled behaviour no document confirms).

## State

| Part                   | Function                                    | Core                                                                                                                                         | Pads         | Pinout                                             | Bridge           | Doc                                      |
| ---------------------- | ------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------- | ------------ | -------------------------------------------------- | ---------------- | ---------------------------------------- |
| 6522 VIA               | ports, timers, shift register               | yes                                                                                                                                          | yes          | 40 of 40                                           | yes              | [doc/via6522.md](doc/via6522.md)         |
| Z85C30 SCC             | two-channel serial                          | asynchronous modes (sync modes are a gap); bus layer                                                                                         | yes          | 40 of 40 (DIP)                                     | yes              | [doc/z85c30.md](doc/z85c30.md)           |
| NCR 53C96 ESP          | SCSI controller                             | initiator role; its DMA port, and a held-access window for it                                                                                | no           | 60 of 100                                          | yes              | [doc/esp53c96.md](doc/esp53c96.md)       |
| NCR 53C90 / 53C90A ESP | SCSI controller                             | the 53C96 core built as each (REGSET), initiator role, 8-bit DMA bus; bus layer                                                              | yes (PLCC)   | 68 of 68 (PLCC), 80 of 80 (QFP)                    | yes              | [doc/esp53c90.md](doc/esp53c90.md)       |
| SCSI target            | the disk end of the cable                   | yes (a test partner, not a chip)                                                                                                             | --           | --                                                 | in the ESP's     | [doc/scsi_target.md](doc/scsi_target.md) |
| MC146818 RTC           | real-time clock, 50 bytes CMOS RAM          | yes; bus layer (Motorola and Intel timing)                                                                                                   | yes          | 24 of 24                                           | yes              | [doc/mc146818.md](doc/mc146818.md)       |
| Am7990 LANCE           | Ethernet controller, bus master             | yes (one FIFO each way: a gap); bus cycle                                                                                                    | yes          | 48 of 48                                           | yes              | [doc/am7990.md](doc/am7990.md)           |
| NCR 53C710             | SCSI I/O processor (SCRIPTS)                | registers, SCRIPTS, DMA, asynchronous initiator (target role, synchronous: gaps); Bus Mode 1                                                 | yes          | 160 of 160                                         | yes              | [doc/ncr53c710.md](doc/ncr53c710.md)     |
| NS16550 UART           | serial with 16-byte FIFOs                   | yes (LSR/MSR test writes are a gap); bus layer                                                                                               | yes          | 40 of 40                                           | yes              | [doc/ns16550.md](doc/ns16550.md)         |
| 8042 (UPI-42)          | PC keyboard and mouse controller            | IBM firmware's behaviour, PS/2 Type 1 (AT layout a gap); bus layer                                                                           | yes          | 40 of 40                                           | yes              | [doc/i8042.md](doc/i8042.md)             |
| Intel 82596            | Ethernet coprocessor, bus master            | linear mode (82586 and segmented modes are a gap); 82596CA bus cycle                                                                         | yes          | 132 of 132 (PGA)                                   | yes              | [doc/i82596.md](doc/i82596.md)           |
| NCR 5380 / 53C80       | SCSI controller (no DMA engine)             | initiator and target roles; its own DMA port (normal and block); 53C80 as a parameter; bus layer                                             | yes          | 40 of 40 (DIP)                                     | yes              | [doc/ncr5380.md](doc/ncr5380.md)         |
| MB87030 SPC            | SCSI controller                             | initiator role, asynchronous; program and DMA transfer, manual transfer                                                                      | no           | no                                                 | no               | [doc/mb87030.md](doc/mb87030.md)         |
| WD33C93A/B SBIC        | SCSI controller                             | initiator role, asynchronous; its DMA port (single-byte, burst); the B as a parameter; bus layer with ALE                                    | yes          | 40 of 40 (DIP)                                     | yes              | [doc/wd33c93.md](doc/wd33c93.md)         |
| YM2149 PSG             | three tones, noise, envelope, two I/O ports | yes (AY-3-8910 as a parameter); bus layer                                                                                                    | yes          | 40 of 40                                           | yes              | [doc/ym2149.md](doc/ym2149.md)           |
| MC68901 MFP            | GPIO and interrupts, four timers, USART     | yes; bus layer with the /IACK daisy chain; synchronous USART partial                                                                         | yes          | 48 of 48 (41 from text, 7 read from the rendering) | yes              | [doc/mc68901.md](doc/mc68901.md)         |
| MK48T02 (MK48T08)      | timekeeper RAM: 2K (8K) SRAM and BCD clock  | yes; the MK48T08 as parameters; SRAM bus layer                                                                                               | yes (24-pin) | 24 of 24                                           | yes (both parts) | [doc/mk48t02.md](doc/mk48t02.md)         |
| MC6850 ACIA            | asynchronous serial, one channel            | yes; E-clocked bus layer                                                                                                                     | yes          | 24 of 24                                           | yes              | [doc/mc6850.md](doc/mc6850.md)           |
| MC6840 PTM             | three 16-bit timers, interrupts             | yes, every mode (continuous, single shot, frequency and pulse width comparison; 16 and dual 8-bit); E-clocked bus layer                      | yes          | 28 of 28 (DIP, from a scan)                        | yes              | [doc/mc6840.md](doc/mc6840.md)           |
| Intel 82072            | floppy disk controller (FIFO, DSR)          | MFM, every command but READ TRACK (FM, polling: gaps); digital data separator; bus layer                                                     | yes          | 40 of 40                                           | yes              | [doc/i82072.md](doc/i82072.md)           |
| WD1772 FDC             | floppy disk controller                      | WD1772, WD1770 as a parameter; MFM and FM, all eleven commands; bus layer                                                                    | yes          | 28 of 28 (DIP, from a scan)                        | yes              | [doc/wd1772.md](doc/wd1772.md)           |
| Intel 8259A PIC        | interrupt controller, cascadable            | every ICW/OCW, nested, rotating and special modes, edge/level, poll, 8086 and MCS-80 acknowledges, cascade; bus layer                        | yes          | 28 of 28                                           | yes              | [doc/i8259a.md](doc/i8259a.md)           |
| CL-GD5446              | VGA GUI controller with BitBLT              | packed-pixel display 8/15/16/24/32 bpp, BitBLT engine, hardware cursor, PCI configuration, PCI target cycle; VGA text and planar a gap       | yes          | 208 of 208                                         | yes              | [doc/gd5446.md](doc/gd5446.md)           |
| SCN2681 DUART          | two-channel serial, counter/timer, ports    | yes (317 checks, 79 of 79 mutants); bus layer (22 checks, 9 of 9); 28- and 24-pin packages a gap                                             | yes          | 40 of 40 (DIP, from a scan)                        | yes              | [doc/scn2681.md](doc/scn2681.md)         |
| SMS OMTI 8621 (board)  | AT-bus Winchester/floppy controller         | fixed-disk host interface (ports, phases, IRQ14, DMA); firmware a controller-side port; bus layers; floppy: 765, image port                  | signals only | no package; AT signals named, read from a scan     | yes              | [doc/omti8621.md](doc/omti8621.md)       |
| Intel 8237A            | four-channel DMA controller                 | every mode, memory-to-memory, cascade (a PC/AT pair tested); its memory port and DACK/device strobes; bus layer with the A15..A8 latch cycle | yes          | 40 of 40 (DIP, from a scan)                        | yes              | [doc/i8237a.md](doc/i8237a.md)           |
| SC-499 (board)         | QIC-02 cartridge tape controller (board)    | host interface: ports, handshakes, status, DMA blocks, IRQ; tape on a drive-side port (223 checks, 75/75 mutants); AT-bus layer              | yes (J1)     | J1: 27 of 27 entries (edge connector)              | yes              | [doc/sc499.md](doc/sc499.md)             |
| TMS9914A GPIB          | IEEE-488 (HP-IB) controller                 | registers, handshakes, addressing, controller, remote/local, polls, DMA request; bus layer (secondary addressing, shadow handshake: gaps)    | yes          | 40 of 40 (DIP, from the text)                      | yes              | [doc/tms9914a.md](doc/tms9914a.md)       |
| CL-CD2401              | four-channel serial controller              | asynchronous mode, all four channels, interrupt contexts and IACK (synchronous protocols, DMA engine: gaps); bus layer                       | yes          | 100 of 100 (MQFP, from the text)                   | yes              | [doc/cd2401.md](doc/cd2401.md)           |
| RP5C01A RTC            | real-time clock, 26 x 4 bits battery RAM    | yes: banks, alarm, 16 Hz / 1 Hz, ADJ, leap counter, host preset and RAM port (213 checks, 192/192 mutants)                                   | no           | no                                                 | no               | [doc/rp5c01.md](doc/rp5c01.md)           |
| MSM6242B RTC           | real-time clock/calendar                    | yes: HOLD/BUSY, STD.P in both modes, STOP/REST/TEST, 30-s adjust, host preset port (208 checks, 182/182 mutants)                             | no           | no                                                 | no               | [doc/msm6242b.md](doc/msm6242b.md)       |

[doc/roadmap.md](doc/roadmap.md) lists the candidate parts and the
machines that use each; [doc/consumers.md](doc/consumers.md) says how a
machine repository takes them.

Every figure here is from simulation. Nothing in this repository has
been validated against a real part.

## Building and testing

Needs `verilator` (5.x) and `yosys`; nothing vendor-specific. The pin
extractions need PyMuPDF and the documents in
`/workspace/files/retrochips-refs/`.

```
make check      lint, then every testbench
make mutants    put known defects back; every one must fail its testbench
make area       yosys cell and flop counts
make pins       re-run every pin-table extraction
make -C rtlbridge check    the C library and its smoke tests
```

A testbench that has never been seen to fail is not evidence, so each
block has a mutation suite (`tb/mutants-<block>.sh`): defects the part's
models are known to grow, each of which must make the testbench fail.
See [AGENTS.md](AGENTS.md) for the procedure.

## Licence

**GNU General Public License version 2 or later** (GPL-2.0-or-later);
see `LICENSE`, and the SPDX line in every file.

"Or later" is deliberate: it is the one licence every intended user can
combine with. amigachips is GPL-2.0-only, macchips is GPL-3.0-or-later,
and QEMU is mostly GPL-2.0-or-later with some GPL-2.0-only files; a
GPL-2.0-or-later part can go into each of them.

It also fixes what may come in. Nothing is copied from amigachips,
whose GPL-2.0-only code cannot be relicensed to "or later"; its method
is followed and its tools may be run from its own tree. The 6522, the
Z85C30, the 53C96, the SCSI target and the extraction tools were written
for macchips by the same author and relicensed from GPL-3.0-or-later
with Daniel's agreement. MAME (BSD-3-Clause), QEMU and Linux are read as
references for what software expects; nothing is copied from them.

<!-- SPDX-License-Identifier: GPL-2.0-or-later -->
