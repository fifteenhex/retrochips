# rtlbridge

The retrochips parts, verilated, as one static library with a C header
per part, so an emulator can call them in place of its own models.

```
make            build/libretrochips.a
make check      the library's own smoke tests (test_*.c)
```

| Header                   | Model(s)                                                                                                          | Notes                                                                                                                                  |
| ------------------------ | ----------------------------------------------------------------------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------- |
| `retrochips_via.h`       | `via6522`, and `via6522_ports` (no counters)                                                                      | one call = one PHI2 tick; shift helpers                                                                                                |
| `retrochips_scc.h`       | `z85c30`                                                                                                          | ticks are PCLKs; RTxC as a ratio; byte-level host side and pins                                                                        |
| `retrochips_esp.h`       | `esp53c96_scsi_bus` as the 53C96 with the held-access window, with its bare DMA port, and as the 53C90 and 53C90A | ticks are CLKs; a SCSI target with host callbacks on the bus                                                                           |
| `retrochips_ns16550.h`   | `ns16550`                                                                                                         | one call = one XIN cycle; accesses take none; SIN/SOUT byte helpers                                                                    |
| `retrochips_mc146818.h`  | `mc146818`                                                                                                        | one call = one OSC1 period; address/data pair helpers                                                                                  |
| `retrochips_ncr53c710.h` | `ncr53c710`, `ncr53c710_scsi_bus`                                                                                 | one tick = one clock with SCLK and BCLK; memory through host callbacks; a SCSI target or the raw cable                                 |
| `retrochips_am7990.h`    | `am7990`                                                                                                          | one call = one TCLK tick; memory callbacks; frames in and out                                                                          |
| `retrochips_i8042.h`     | `i8042`                                                                                                           | ports 60h/64h take no time; keyboard and mouse as byte pipes on the real lines                                                         |
| `retrochips_i82596.h`    | `i82596`                                                                                                          | ticks are CLKs; TxC/RxC made by the library; memory through host callbacks in address order; frames in and out                         |
| `retrochips_ncr5380.h`   | `ncr5380` twice: as the 5380 and as the 53C80                                                                     | ticks are model clocks; its DMA port; a SCSI target with host callbacks                                                                |
| `retrochips_ym2149.h`    | `ym2149`, `ym2149_ay`                                                                                             | one call = one CLOCK period; levels per tick; render at a host rate                                                                    |
| `retrochips_mc68901.h`   | `mc68901`                                                                                                         | one call = one XTAL cycle; accesses take none; /IACK; USART byte helpers                                                               |
| `retrochips_mk48t02.h`   | `mk48t02`, `mk48t08`                                                                                              | one call = one 32.768 kHz tick; set/get time through the W and R bits; NVRAM load/save                                                 |
| `retrochips_mc6850.h`    | `mc6850`                                                                                                          | one call = one E cycle, an access too; TX/RX CLK as a ratio; byte helpers                                                              |
| `retrochips_mc6840.h`    | `mc6840`                                                                                                          | one call = one E cycle, an access too; /Cx and /Gx as levels or a /Cx clock ratio                                                      |
| `retrochips_wd33c93.h`   | `wd33c93` twice: as the A and as the B                                                                            | ticks are CLKs; registers by A0; its DMA port; a SCSI target with host callbacks                                                       |
| `retrochips_i82072.h`    | `i82072`                                                                                                          | one call = one 24 MHz oscillator period; its DMA port; drives built from host sector callbacks                                         |
| `retrochips_wd1772.h`    | `wd1772`, `wd1770`                                                                                                | one tick = one CLK; drives serving sector images through the pins; raw pins                                                            |
| `retrochips_i8259a.h`    | `i8259a`, once or twice (a master and a slave, wired in the shim)                                                 | no clock: calls take no time; set_ir per line; ack runs a whole INTA sequence, 8086 or MCS-80                                          |
| `retrochips_gd5446.h`    | `gd5446`                                                                                                          | ticks are pixel clocks; PCI-lane accesses in five spaces; a frame grabber, and a C render of the same register state                   |
| `retrochips_scn2681.h`   | `scn2681`                                                                                                         | one call = one X1 period; accesses take none; far ends on RxD/TxD                                                                      |
| `retrochips_omti8621.h`  | `omti8621`                                                                                                        | one model clock = 1 us; ports, port-0 words, -DACK words; the controller side through host callbacks                                   |
| `retrochips_i8237a.h`    | `i8237a`                                                                                                          | one tick = one CLK; accesses take none; memory and device bytes through host callbacks; HLDA automatic or the host's (a cascaded pair) |
| `retrochips_sc499.h`     | `sc499` (the board, not a chip)                                                                                   | one clock = 1 us, an access or DMA byte one of them; 8237 cycles with T/C; the drive side polled                                       |
| `retrochips_cd2401.h`    | `cd2401`                                                                                                          | ticks are CLKs; accesses take none; the acknowledge with its no-answer case; byte helpers per channel                                  |
| `retrochips_tms9914a.h`  | `tms9914a`                                                                                                        | one call = one phi cycle; accesses take none; lines 1 = true; DMA cycles; a far end of the cable (talker and listener byte helpers)    |

Each part is a fragment, `<part>.mk`, appending to `MODELS`, `SHIMS` and
`TESTS` (see the Makefile's header), so adding a part edits no shared
file. One archive, one copy of the Verilator runtime: two archives each
carrying it would collide at the emulator's link. Link with
`-lstdc++ -lpthread -lm`.

The tests check the LIBRARY -- that a call reaches the model the way the
header says -- not the chip, which is `tb/`'s business.

## Conventions for a header

* Every function is `retrochips_<part>_*` and the object type is
  `Retrochips<Part>`, so a host can hold any number of instances.
* **Time is the host's.** The model has no clock of its own: the host
  says how many of the part's own clocks (PHI2, PCLK, CLK) have passed.
  A register access is itself one such clock where the part completes
  an access on one, and the header says so; a `_ticks()` counter lets a
  host subtract the ones it spent on accesses.
* Pins the host drives are levels; pins the part drives are read back
  as out/oe pairs, with open-drain outputs as "pulling low".
* A bus-master part (a DMA engine) gets memory through callbacks the
  host registers: read and write of a byte, word or longword at a bus
  address, returning an error flag. The shim runs the part's memory
  port against them.
* A cost figure (ns per tick on this VM) belongs in the header comment,
  measured, so a host can decide how often to run the part.

## Cost

Measured on this VM by each `test_*.c` (which prints it), while other
jobs shared the machine, so these are upper figures:

| Part     | Cost                                   | At the part's own rate                                                                                                                                                           |
| -------- | -------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| 6522     | 100-170 ns per PHI2 tick               | 8-13% of a core at 783.36 kHz (macchips' measurement)                                                                                                                            |
| Z85C30   | 250-340 ns per PCLK                    | more than a core at 3.6864 MHz: tick it only while a channel is busy, or in bursts                                                                                               |
| 53C96    | about 600 ns per CLK                   | ten cores at 16.5 MHz: a SCSI bus has no real-time content, so run it only while a command is in progress, as fast as it goes                                                    |
| 16550    | 90-190 ns per XIN cycle                | a fifth of a core at 1.8432 MHz                                                                                                                                                  |
| MC146818 | 70-80 ns per OSC1 tick                 | 2.5 ms per second at 32.768 kHz; 0.3 s per second at 4.194304 MHz                                                                                                                |
| 53C710   | 160-440 ns per clock                   | run only while SCRIPTS run, as the 53C96                                                                                                                                         |
| Am7990   | 140-160 ns per TCLK                    | 1.5 cores at 10 MHz: tick in bursts, or only while a ring is active                                                                                                              |
| 8042     | about 180 ns per tick                  | 14% of a core at 800k ticks/s (a 12 MHz crystal)                                                                                                                                 |
| 82596    | 110-135 ns per CLK                     | three cores at 25 MHz: tick while there is work                                                                                                                                  |
| 5380     | 330-490 ns per model clock             | measured at load 61; run only while a command is in progress                                                                                                                     |
| YM2149   | 50-90 ns per CLOCK                     | 10-20% of a core at 2 MHz                                                                                                                                                        |
| MC68901  | 185-310 ns per XTAL cycle              | half to three quarters of a core at 2.4576 MHz                                                                                                                                   |
| MK48T02  | 50-80 ns per 32.768 kHz tick           | 1.6-2.6 ms per emulated second                                                                                                                                                   |
| MC6840   | 106-113 ns per E tick                  | 11% of a core per MHz of E, all three timers running                                                                                                                             |
| MC6850   | 50-95 ns per E tick                    | 4-8% of a core at 800 kHz                                                                                                                                                        |
| WD33C93  | 590-650 ns per CLK                     | run only while a command is in progress, as the 53C96                                                                                                                            |
| 82072    | 145-514 ns per oscillator period       | 3.5 times slower than real time at best: run while a command is in progress                                                                                                      |
| WD1772   | 100-110 ns per CLK                     | 0.8-0.9 of a core at 8 MHz: tick while MO is high                                                                                                                                |
| GD5446   | 213 ns per tick, displaying at 16 bpp  | a 640 x 480 frame is about 350,000 ticks, 75 ms, so a host should draw with render() (0.02 ms for 128 x 32) and clock the RTL for proof; a 512 x 256 8-bpp fill is 213,585 ticks |
| SCN2681  | 136-159 ns per X1 tick                 | half a core at 3.6864 MHz (0.50-0.59 s per emulated second): tick in bursts                                                                                                      |
| OMTI8621 | 137-152 ns per model clock             | a 1056-byte READ is 2141 clocks, 0.3 ms; a clock stands for 1 us, so about seven times faster than the board                                                                     |
| 8237A    | 235-275 ns per CLK, callbacks included | 1.2-1.4 cores at 5 MHz: clock it while a DREQ or a register write has given it work                                                                                              |
| SC-499   | 121-187 ns per microsecond             | 12-19% of a core in real time; idle between commands, so a host may tick it in bursts                                                                                            |
| CD2401   | 790 ns per CLK                         | sixteen cores at 20 MHz: tick only while a channel is busy, or in steps; the timers and the firmware initialisation count ticks                                                  |
| TMS9914A | 190-420 ns per phi tick                | a tenth of a core at 500 kHz, about a core at 2 MHz; tick while a transfer is in progress                                                                                        |

## Who uses it

macchips builds the same RTL into its own `libmacchips.a` (with its own
shims) from its retrochips submodule, so QEMU's `q800` links one
library; see `doc/consumers.md`.

<!-- SPDX-License-Identifier: GPL-2.0-or-later -->
