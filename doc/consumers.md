# How a machine repository uses retrochips

## As a submodule

```
git submodule add /workspace/git/retrochips.git retrochips
git config -f .gitmodules submodule.retrochips.branch master
```

The RTL is compiled in place from `retrochips/rtl/`. Nothing is copied,
so a fix here reaches every machine with a submodule bump.

A repository that itself is a submodule of something else (macchips
inside smol68k) makes retrochips a *nested* submodule: the outer
repository must check out with `git submodule update --init --recursive`
or the inner tree is empty.

## File lists

Each part's `rtl/<part>/block.mk` is the authoritative list of its
sources, in compile order, relative to the retrochips root:

```
make -s -C retrochips srclist B=z85c30
rtl/common/rc_sync.sv rtl/z85c30/z85c30_chan.sv rtl/z85c30/z85c30.sv
```

A machine's Makefile can call that, or include the fragment after
setting `COMMON := rtl/common/rc_sync.sv` and prefixing the paths.
Vivado file lists (Tcl) have to spell the paths out; they are short.

Include directories: none of the parts uses `` `include ``, so none is
needed. Lint waivers: add `rtl/retrochips.vlt` to a Verilator run that
lints these files.

## Names

Every module is the part number (`via6522`, `z85c30`, `esp53c96`) or
carries it as a prefix; the shared helper is `rc_sync`. That is so a
build can hold retrochips, macchips and amigachips together, as
smol68k's does, without two modules of one name.

## Parameters instead of forks

Where a machine has a part built differently, that is a parameter of
the part here, named for what it changes. The IOSB's VIA2 is
`via6522 #(.HAS_TIMERS(0), .HAS_SR(0), .IFR0_LIVE(1))`.

## The C models

`rtlbridge/` builds `libretrochips.a` with a header per part
(`retrochips_<part>.h`). An emulator that links one machine library
should not link this one as well -- each carries a copy of the
Verilator runtime. A machine repository that already has its own bridge
library (macchips) builds the retrochips RTL into it instead, from the
submodule, with its own shims; that is how QEMU's `q800` keeps linking
a single `libmacchips.a`.

## Current consumers

| Repository | How                                                                                                                                                                                                                                                   |
| ---------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| macchips   | submodule at `retrochips/`; 6522, Z85C30, 53C96 and the SCSI target taken from it                                                                                                                                                                     |
| amigachips | submodule at `retrochips/` (branch `intern-picasso4-20261222`); the CL-GD5446 inside its `rtl/picasso4` (the Picasso IV card), built into `libamigachips.a` with the render from `rtlbridge/gd5446_shim.cpp` compiled `RETROCHIPS_GD5446_RENDER_ONLY` |

<!-- SPDX-License-Identifier: GPL-2.0-or-later -->
