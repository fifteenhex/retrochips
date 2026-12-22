# rtlbridge

The retrochips parts, verilated, as one static library with a C header
per part, so an emulator can call them in place of its own models.

```
make            build/libretrochips.a
make check      the library's own smoke tests (test_*.c)
```

| Header             | Model(s)                                     | Notes                                   |
| ------------------ | -------------------------------------------- | --------------------------------------- |
| `retrochips_via.h` | `via6522`, and `via6522_ports` (no counters) | one call = one PHI2 tick; shift helpers |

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

## Who uses it

macchips builds the same RTL into its own `libmacchips.a` (with its own
shims) from its retrochips submodule, so QEMU's `q800` links one
library; see `doc/consumers.md`.
