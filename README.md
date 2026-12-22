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

| Part          | Function                       | Core                                                                                                                                   | Pads | Pinout         | Bridge       | Doc                                      |
| ------------- | ------------------------------ | -------------------------------------------------------------------------------------------------------------------------------------- | ---- | -------------- | ------------ | ---------------------------------------- |
| 6522 VIA      | ports, timers, shift register  | yes                                                                                                                                    | yes  | 40 of 40       | yes          | [doc/via6522.md](doc/via6522.md)         |
| Z85C30 SCC    | two-channel serial             | asynchronous modes (sync modes are a gap); bus layer                                                                                   | yes  | 40 of 40 (DIP) | yes          | [doc/z85c30.md](doc/z85c30.md)           |
| NCR 53C96 ESP | SCSI controller                | initiator role; its DMA port, and a held-access window for it                                                                          | no   | 60 of 100      | yes          | [doc/esp53c96.md](doc/esp53c96.md)       |
| SCSI target   | the disk end of the cable      | yes (a test partner, not a chip)                                                                                                       | --   | --             | in the ESP's | [doc/scsi_target.md](doc/scsi_target.md) |
| CL-GD5446     | VGA GUI controller with BitBLT | packed-pixel display 8/15/16/24/32 bpp, BitBLT engine, hardware cursor, PCI configuration, PCI target cycle; VGA text and planar a gap | yes  | 208 of 208     | yes          | [doc/gd5446.md](doc/gd5446.md)           |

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
