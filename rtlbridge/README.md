# rtlbridge

The retrochips parts, verilated, as one static library with a C header
per part, so an emulator can call them in place of its own models.

```
make            build/libretrochips.a
make check      the library's own smoke tests (test_*.c)
```

| Header                | Model(s)                                                        | Notes                                                                                                                |
| --------------------- | --------------------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------- |
| `retrochips_via.h`    | `via6522`, and `via6522_ports` (no counters)                    | one call = one PHI2 tick; shift helpers                                                                              |
| `retrochips_scc.h`    | `z85c30`                                                        | ticks are PCLKs; RTxC as a ratio; byte-level host side and pins                                                      |
| `retrochips_esp.h`    | `esp_scsi_bus` twice: bare DMA port, and the held-access window | ticks are CLKs; a SCSI target with host callbacks on the bus                                                         |
| `retrochips_gd5446.h` | `gd5446`                                                        | ticks are pixel clocks; PCI-lane accesses in five spaces; a frame grabber, and a C render of the same register state |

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

| Part   | Cost                                  | At the part's own rate                                                                                                                                                           |
| ------ | ------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| 6522   | 100-170 ns per PHI2 tick              | 8-13% of a core at 783.36 kHz (macchips' measurement)                                                                                                                            |
| Z85C30 | 250-340 ns per PCLK                   | more than a core at 3.6864 MHz: tick it only while a channel is busy, or in bursts                                                                                               |
| 53C96  | about 600 ns per CLK                  | ten cores at 16.5 MHz: a SCSI bus has no real-time content, so run it only while a command is in progress, as fast as it goes                                                    |
| GD5446 | 213 ns per tick, displaying at 16 bpp | a 640 x 480 frame is about 350,000 ticks, 75 ms, so a host should draw with render() (0.02 ms for 128 x 32) and clock the RTL for proof; a 512 x 256 8-bpp fill is 213,585 ticks |

## Who uses it

macchips builds the same RTL into its own `libmacchips.a` (with its own
shims) from its retrochips submodule, so QEMU's `q800` links one
library; see `doc/consumers.md`.
