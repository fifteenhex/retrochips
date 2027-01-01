# SCSI target (the card's disk on the Quadra's SCSI bus)

Status: **core**, tested together with the 53C96 through
`esp_scsi_bus`, mutation suite. It is not a recreation of a chip: it is
the device at the other end of the cable, whose commands the board
carries out (a disk image, a CD image), so that the 53C96 and the ROM's
and Linux's SCSI code run unchanged against storage the FPGA card has.

## Files

| File                        | What it is                                                 |
| --------------------------- | ---------------------------------------------------------- |
| `rtl/scsi/scsi_target.sv`    | the target: selection, phases, REQ/ACK, host port          |
| `rtl/esp53c96/esp_scsi_bus.sv`   | the 53C96 and the target on one wired-OR bus               |
| `tb/tb_esp_scsi_bus.cpp`    | 134 checks: the pair, with a C++ disk behind the host port |
| `tb/mutants-scsi_target.sh` | 20 mutations, each required to fail `tb_esp_scsi_bus`      |

`make area`: 1444 cells and 268 flops (generic yosys cells).

## Sources

ANSI X3.131-1986 (SCSI-1) for the bus phases and the handshake, as the
NCR 53C94/95/96 data sheet (February 1990) draws them from the target's
side (target asynchronous send and receive, pp. 54-55); the CDB length
from the group code as the same data sheet gives it for its own target
role (p. 16, p. 35). The message codes (IDENTIFY $80-$FF, COMMAND
COMPLETE $00, EXTENDED $01, MESSAGE REJECT $07, NOP $08, ABORT $06, BUS
DEVICE RESET $0C, two-byte messages $20-$2F) are SCSI-2's.

## What it does

1. **Selection**: BSY false, SEL true, I/O false, one of the IDs in
   `id_mask` on the data bus and at most one other bit (the initiator's
   ID). After a deskew it asserts BSY and waits for SEL to go. If several
   of its IDs are on the bus the lowest is taken. `cmd_id` says which.
2. **MESSAGE OUT** if ATN was asserted with the selection: it takes
   bytes for as long as the initiator holds ATN (the initiator drops ATN
   before the ACK of its last byte). IDENTIFY sets the LUN. NOP and
   MESSAGE REJECT are ignored. An extended message (SDTR, WDTR), a
   two-byte message or anything else is answered with **MESSAGE REJECT**
   in MESSAGE IN, which leaves the initiator asynchronous and narrow --
   what Linux's `esp_scsi` expects of a target that will not negotiate.
   ABORT and BUS DEVICE RESET send it to bus free.
3. **COMMAND**: the first byte's group gives the length (0, 3, 4, 6: 6
   bytes; 1, 2, 7: 10; 5: 12; 3 and 4 are reserved and taken as 6, as
   the 53C96 does). ATN during the CDB sends it to MESSAGE OUT again
   afterwards.
4. **The host**: `cmd_valid` is held with `cmd_id`, `cmd_lun`
   (IDENTIFY's, or CDB byte 1 bits 7..5 when there was none), `cmd_cdb`
   (byte 0 in bits 127..120) and `cmd_len` until `cmd_ack`. Then
   `rsp_ready` is held until `rsp_valid` gives the direction (0 none,
   1 DATA IN, 2 DATA OUT), the length in bytes and the status byte.
5. **DATA IN**: each byte is taken from `di_byte` when `di_valid` and
   `di_ready` are both high, then put on the bus. **DATA OUT**: each
   byte received is offered on `do_byte` with `do_valid` until
   `do_ready`, and REQ is released only then, so a slow host holds the
   initiator (flow control by the handshake itself).
6. **STATUS** with the host's status byte, **MESSAGE IN** with COMMAND
   COMPLETE, and when the initiator releases ACK (the 53C96 holds it
   until message accepted), bus free.

`busy` is high while it asserts BSY. A SCSI reset (RST) at any time
drops everything and pulses `bus_reset` if it was connected; a host
must then forget the command in progress.

Timing: the handshake runs on the core clock; the two delays the
standard sets are counted in `tick`s, `SETTLE` (bus settle, 400 ns,
between setting the phase lines and REQ) and `DESKEW` (data on the bus
before REQ, at least 55 ns). The defaults, 32 and 5, are for `tick`
tied high at 77 MHz. The bus settle delay is for a change of phase: the
second and later bytes of a command, data in or data out phase follow
the end of the last handshake by the data set-up alone (until 31 Dec 2026
every byte waited out the 400 ns, which cost a 53C90 at 5 MHz a quarter
of its data rate: Sun-3/80 build, `tb/sun3x/espread.sh`).

`SEL_REQ_DLY` (ticks, default 0) is a target's own latency between the
initiator releasing SEL and its first REQ, added to `SETTLE` (1 Jan 2027).
A microcontroller target (a BlueSCSI) sets its phase lines in software,
tens of us after selection; the RTL target does it in `SETTLE`. The
WD33C93's service request after a Select without ATN waits for that REQ
(doc/wd33c93.md "Unverified facts"). `wd33c93_scsi_bus` passes it through
and a machine sets it for its `tick` rate; nothing measured gives a value.

## Host interface

```systemverilog
output var logic         cmd_valid,   // held until cmd_ack
output var logic [2:0]   cmd_id,
output var logic [2:0]   cmd_lun,
output var logic [127:0] cmd_cdb,     // byte 0 in bits 127..120
output var logic [4:0]   cmd_len,
input  var logic         cmd_ack,
output var logic         rsp_ready,   // added: the response is taken when both are high
input  var logic         rsp_valid,
input  var logic [1:0]   rsp_dir,     // 0 none, 1 data in, 2 data out
input  var logic [31:0]  rsp_len,
input  var logic [7:0]   rsp_status,
input  var logic         di_valid,
input  var logic [7:0]   di_byte,
output var logic         di_ready,
output var logic         do_valid,
output var logic [7:0]   do_byte,
input  var logic         do_ready,
output var logic         busy,
output var logic         bus_reset    // added: RST seen while connected
```

Against the shape in the task, `rsp_ready` was added (without it a host
cannot tell when its response was taken) and `bus_reset`. A host that
answers a command with fewer bytes than the initiator asked for simply
gives a shorter `rsp_len`; the 53C96 sees the phase change and reports
the residual in its counter.

## Tested

`tb_esp_scsi_bus` runs the 53C96 and this target through INQUIRY
(also an odd-length one), TEST UNIT READY with and without IDENTIFY, READ(10) of two blocks,
WRITE(10) (also with a host that takes a byte only every other clock),
a command the disk refuses (CHECK CONDITION, no data phase), the ROM's
probe (DMA select without ATN, five CDB bytes by the FIFO register and
one by pseudo-DMA, command complete, message accepted), non-DMA
transfers a byte at a time, select with ATN and stop followed by an
SDTR answered with MESSAGE REJECT, a selection time-out on an absent
ID, and a SCSI reset in the middle of a command.

## Gaps

* **Disconnect and reselection**: it never disconnects.
* **Parity checking**: it generates odd parity but does not check the
  initiator's; a parity error is never answered with RESTORE POINTERS
  or a retry.
* **ATN during DATA, STATUS or MESSAGE IN** is not acted on until the
  next point where it looks (after the CDB, after a message).
* **Synchronous transfers and wide transfers**: always refused.
* **Linked commands**, **tagged queuing**, **ABORT TAG** and the
  rest of SCSI-2's messages beyond the ones above.
* **Arbitration**: it never arbitrates (it never reselects).

## Unverified facts

* **How long a real target takes** to answer selection and between
  bytes: the delays here are the standard's minimums or a few clocks.
* **The LUN without IDENTIFY** from CDB byte 1 (SCSI-1 practice; the
  ROM's selection without ATN uses it).

<!-- SPDX-License-Identifier: GPL-2.0-or-later -->
