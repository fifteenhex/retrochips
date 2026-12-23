# tools

Every pin table in this repository is extracted from a document by one
of these, never typed. Each part's exact command is in
`tools/pins/<part>.sh`, which `make pins` re-runs; each part's doc
explains what its document's text layer lost and what was read from a
rendering instead. The rules every tool here keeps: print every repair
it makes, report a pin missing or found twice, exit 1 on either, and
take any reading of a garbled word from the command line (so the
command records it), never from inference.

Several tools exist because documents fail in different ways; a new
part should try them in this order before writing another.

| Tool                | For a document whose ...                                                                                                                             | Used by                |
| ------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------- | ---------------------- |
| `dip_ocr.py`        | DIP drawing has names and numbers in its text layer (`--read-as`, `--face`, `--keep-case` for damage)                                                | 6522, Z85C30           |
| `dip_supplies.py`   | ... as above, with a supply pin named more than once (wraps `dip_ocr.py`)                                                                            | Am7990, YM2149         |
| `dip_names.py`      | DIP drawing has the names but no numbers: numbered by the package's order, every column checked for even spacing                                     | MC146818, 5380         |
| `dip_sub.py`        | DIP drawing has the numbers but bus names collapse (A5, A6, A8 all read `As`)                                                                        | MK48T02                |
| `dip_rows.py`       | DIP drawing splits subscripts and functions into separate words (`V` `DD`)                                                                           | 8042                   |
| `dip_pins.py`       | DIP drawing where one OCR word stands for several pins; readings asserted per pin                                                                    | WD33C93                |
| `dip_merge.py`      | drawing is printed twice, each printing losing different words: merged by row                                                                        | MC68901                |
| `fig_pins.py`       | package drawing is damaged but a block diagram labels every pin with its number                                                                      | MC6850                 |
| `pin_list.py`       | pins are listed as rows of "number name" text (a pin function table)                                                                                 | 16550                  |
| `pin_desc.py`       | pin description table gives symbol and DIP number columns, with supplies listed once for several pins                                                | 82072, 8259A           |
| `pga_xref.py`       | PGA's pins are given as a "cross reference by pin name" table                                                                                        | 82596                  |
| `qfp_glyphs.py`     | QFP drawing has rotated labels with no text layer: read from the glyphs, learning the font from the page's own labels                                | 53C710                 |
| `qfp_seq.py`        | QFP/PLCC drawing prints only every other pin number: labels numbered by position, every printed number must agree                                    | 53C90                  |
| `dip_scan.py`       | DIP drawing is a scan with no text layer at all: glyphs matched against a drawn font, overbars found in the picture                                  | WD1772                 |
| `dip_boxed.py`      | ... as above, with the pin numbers in boxes: the box outlines erased from the number strips (wraps `dip_scan.py`)                                    | SCN2681                |
| `dip_scan_order.py` | DIP drawing is a scan with no text layer and prints names only, in pin order: read as `dip_scan.py` does, numbered as `dip_names.py` does            | MC6840                 |
| `dip_scan_set.py`   | DIP drawing is a scan whose glyphs read too poorly to pair: rows numbered by position, printed numbers checked, names from the data sheet's own list | 8237A                  |
| `col_pairs.py`      | connector table is a PIN column beside a NAME column, paired by row; whole-cell readings                                                             | SC-499 (J1)            |
| `txt_qfp.py`        | QFP drawing survives only as text (no PDF): runs of numbers and of names, paired by a pin table read as checks                                       | CD2401                 |
| `til_rows.py`       | connector is a three-row table (A, B, C)                                                                                                             | (macchips' NuBus card) |

Other extraction tools: `hex_table.py` (a translation table of hex
bytes, the 8042's set 2 to set 1 table, `tools/tables/`) and
`ym2149_dac.py` (digitises the YM2149's DAC curve from its drawing).

All but `txt_qfp.py` need PyMuPDF, installed in the user's site-packages on this VM, so
they run with plain `python3` (or `python3 -P`), not `python3 -I`, and
from outside the directory the PDF is in.

<!-- SPDX-License-Identifier: GPL-2.0-or-later -->
