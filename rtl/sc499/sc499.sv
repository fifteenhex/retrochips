// sc499.sv - Archive SC-499 QIC-02/QIC-36 cartridge tape controller
// board, modelled at its host interface (the AT-bus ports, the
// REQUEST/READY command handshake, the six-byte READ STATUS, DMA blocks
// and the interrupt). The board's own processor and its firmware are not
// recreated: the tape-level work (positioning, blocks, file marks) is
// handed to a DRIVE SIDE port that a host program plays.
//
// Sources (doc/sc499.md gives the page for every rule and lists what is
// modelled without a document):
//   [H] Apollo Domain Engineering Handbook rev 4 (Jan 1987) ch. 12,
//       "CARTRIDGE TAPE", book pp. 12-4..12-6
//   [S] Apollo 008845 Specification for QIC-36 Tape Controller (Jan 1986)
//   [G] Archive SC-499 Tape Controller Information Guide
//
// Ports (base +n) [H 12-4..12-6, S 20-21, G 12]:
//   +0 read   data register: the READ STATUS bytes
//   +0 write  command register
//   +1 read   status:  7 irq (0 = asserted), 6 rdy (0 = asserted),
//                      5 exc (0 = asserted), 4 done, 3 dir, 2..0 unused,
//                      reading 1 (doc/sc499.md: AEGIS compares 0xF7, 0x57)
//   +1 write  control: 7 rst, 6 req, 5 ien, 4 dni, 3..0 unused
//   +2 write  DMA go (any value)
//   +3 write  DMA reset (any value)
//
// CPU port: `cs` is the board's address decode (A9..A2 and AEN, already
// done by the host); `rd`/`wr` are one-clock strobes, the clock on which
// a read or write happens; `dout` is valid during it.
//
// DMA port (AT DRQn / /DACKn, one byte per /DACK cycle): `dack` is /DACK
// asserted (a level); `rd`/`wr` while `dack` is high are the /IOR and
// /IOW of a DMA cycle (a byte moved through `dout`/`din`); `tc` is T/C,
// sampled with the strobe.
//
// Time: `tick` is a 1 microsecond enable. The delays the documents give
// are parameters in microseconds.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module sc499 #(
    // READY returned for a command byte after REQUEST [G 20 Fig 1-8:
    // more than 10 us after EXCEPTION goes; G 19 Fig 1-7: under 500 ms]
    parameter int unsigned T_ACK    = 20,
    // READY dropped after REQUEST is dropped [G 19-21: 20 us < t < 100 us]
    parameter int unsigned T_RDYOFF = 20,
    // the next status byte's READY after REQUEST is dropped [G 22
    // Fig 1-10: at least 20 us]
    parameter int unsigned T_STAT   = 20,
    // power-on confidence test: EXCEPTION after a reset [G 11, S 11:
    // "within five seconds"; the length is not documented]
    parameter int unsigned T_POC    = 100000
) (
    input  var logic       clk,
    input  var logic       rst,        // RESET DRV
    input  var logic       tick,       // 1 us enable

    // AT bus: registers
    input  var logic       cs,
    input  var logic       rd,
    input  var logic       wr,
    input  var logic [1:0] a,
    input  var logic [7:0] din,
    output var logic [7:0] dout,
    output var logic       dout_oe,

    // AT bus: DMA and interrupt
    input  var logic       dack,       // /DACK asserted
    input  var logic       tc,         // T/C
    output var logic       drq,
    output var logic       irq,        // the IRQ line's level when driven
    output var logic       irq_oe,     // IRQ driven (tri-stated while IEN = 0)

    // drive side: commands
    output var logic       cmd_valid,  // held until cmd_ready
    output var logic [7:0] cmd_byte,
    input  var logic       cmd_ready,
    // drive side: the outcome of a command, or of each block step
    output var logic       rsp_ready,  // taken when rsp_valid is high with it
    input  var logic       rsp_valid,
    input  var logic [2:0] rsp_code,
    // drive side: data from tape (a READ)
    input  var logic       di_valid,
    input  var logic [7:0] di_byte,
    output var logic       di_ready,
    // drive side: data to tape (a WRITE)
    output var logic       do_valid,
    output var logic [7:0] do_byte,
    input  var logic       do_ready,
    // drive side: the cartridge
    input  var logic       cart_in,    // CIN: cartridge in place
    input  var logic       wprot,      // the safe plug in the safe position
    input  var logic       at_bot,     // tape at the beginning
    output var logic       drv_reset   // the controller is resetting the drive
);

    // ---- drive-side response codes --------------------------------------
    localparam logic [2:0] R_OK    = 3'd0;  // command complete
    localparam logic [2:0] R_BLOCK = 3'd1;  // a block can move (READ, WRITE)
    localparam logic [2:0] R_FM    = 3'd2;  // file mark detected
    localparam logic [2:0] R_EOM   = 3'd3;  // end of media
    localparam logic [2:0] R_NOD   = 3'd4;  // no data detected
    localparam logic [2:0] R_UDE   = 3'd5;  // unrecoverable data error
    localparam logic [2:0] R_ILL   = 3'd6;  // illegal command

    // the byte a file mark's DMA cycle carries: the first of the mark's
    // pattern, as MAME's sc499 delivers it (unverified (MAME))
    localparam logic [7:0] FM_BYTE = 8'hDE;

    // ---- command types [H 12-5] -------------------------------------------
    localparam logic [2:0] C_SELECT = 3'b000;
    localparam logic [2:0] C_WRITE  = 3'b010;
    localparam logic [2:0] C_WFM    = 3'b011;
    localparam logic [2:0] C_READ   = 3'b100;
    localparam logic [2:0] C_STATUS = 3'b110;
    localparam logic [2:0] C_RSVD   = 3'b111;

    typedef enum logic [3:0] {
        S_HELD,     // the board's processor held in reset (control rst)
        S_POC,      // power-on confidence test
        S_IDLE,     // READY: a command may be sent
        S_EXC,      // EXCEPTION: a command (READ STATUS) may be sent
        S_ACK,      // REQUEST seen: READY returns after T_ACK
        S_ACKD,     // READY returned: waiting for REQUEST to drop
        S_DROP,     // REQUEST dropped: READY goes after T_RDYOFF
        S_POST,     // the command offered to the drive side
        S_RSP,      // waiting for the drive side's outcome
        S_BLK,      // a block is moving (or ready to)
        S_FLUSH,    // the rest of a block cut short by T/C or DMA reset
        S_FMB,      // a file mark met mid-transfer: one more byte by DMA
        S_SWAIT,    // READ STATUS: next byte after T_STAT
        S_SRDY,     // READ STATUS: byte presented with READY
        S_SREQ      // READ STATUS: REQUEST seen, waiting for it to drop
    } state_t;

    state_t      st;
    logic [23:0] tmr;
    logic [7:0]  cmd_r;          // the command register (port 0 write)
    logic [7:0]  cur;            // the command being executed
    logic [7:0]  data_r;         // the data register (port 0 read)
    logic [2:0]  sidx;           // status byte index
    logic        c_rst, c_req, c_ien, c_dni;
    logic        rdy, exc, done, dir;
    logic        go;             // DMA go seen for this block
    logic [8:0]  cnt;            // bytes of the block moved
    logic        ob_full;        // a byte for the drive side, not yet taken
    logic [7:0]  ob;
    // sticky status bits [H 12-4, 12-5]
    logic        s_fm, s_eom, s_ude, s_bnl, s_nod, s_ill, s_por;

    wire [2:0] ctype   = cur[7:5];
    wire       is_read = (ctype == C_READ);

    // ---- register strobes ---------------------------------------------------
    wire reg_rd   = cs && rd && !dack;
    wire reg_wr   = cs && wr && !dack;
    wire w_cmd    = reg_wr && (a == 2'd0);
    wire w_ctl    = reg_wr && (a == 2'd1);
    wire w_go     = reg_wr && (a == 2'd2);
    wire w_rstdma = reg_wr && (a == 2'd3);

    // REQUEST's edges, taken from the control write itself so the board
    // answers on the clock of the write (G 19: READY within 1 us); DMA
    // reset clears the bit too
    wire req_rise = w_ctl && din[6] && !c_req;
    wire req_fall = c_req && ((w_ctl && !din[6]) || w_rstdma);

    // ---- the status bytes [H 12-4, 12-5] -------------------------------------
    // Bit 7 of each byte is set when any other bit of it is (the status
    // summary table, H 12-5). Bytes 2..5 are the data error and underrun
    // counters, not modelled (zero).
    wire [6:0] st0_lo = {!cart_in, 1'b0, wprot, s_eom, s_ude, s_bnl, s_fm};
    wire [6:0] st1_lo = {s_ill, s_nod, 1'b0, at_bot, 1'b0, 1'b0, s_por};
    wire [7:0] st0    = {|st0_lo, st0_lo};
    wire [7:0] st1    = {|st1_lo, st1_lo};

    function automatic logic [7:0] sbyte(input logic [2:0] i);
        case (i)
            3'd0:    sbyte = st0;
            3'd1:    sbyte = st1;
            default: sbyte = 8'h00;
        endcase
    endfunction

    // ---- the DMA data path ---------------------------------------------------
    wire in_blk   = (st == S_BLK);
    wire in_fmb   = (st == S_FMB);
    wire byte_avl = is_read ? di_valid : !ob_full;
    // a file mark met while DMA go is up costs the transfer ONE byte: the
    // board asks for the next byte before it knows the block is a mark
    // (doc/sc499.md "A file mark in a transfer"; UNVERIFIED on hardware)
    assign drq    = go && ((in_blk && byte_avl) || in_fmb);
    wire dma_rd   = dack && rd && drq && is_read;
    wire dma_wr   = dack && wr && drq && !is_read;
    wire dma_byte = dma_rd || dma_wr;
    // nothing to drain once the block is whole: the next block's first byte
    // may already be on offer from a streaming drive and is not ours to drop
    wire flush_rd = (st == S_FLUSH) && is_read && di_valid && cnt != 9'd0;
    wire flush_wr = (st == S_FLUSH) && !is_read && !ob_full;
    wire last     = (cnt == 9'd511);

    assign di_ready = dma_rd || flush_rd;
    assign do_valid = ob_full;
    assign do_byte  = ob;

    // ---- outputs ---------------------------------------------------------------
    wire irqf = rdy || exc || (done && c_dni);
    assign irq    = irqf;
    assign irq_oe = c_ien;
    assign drv_reset = (st == S_HELD);

    assign cmd_valid = (st == S_POST);
    assign cmd_byte  = cur;
    assign rsp_ready = (st == S_RSP);

    always_comb begin
        if (dack)
            dout = in_fmb ? FM_BYTE : di_byte;
        else if (a == 2'd0)
            dout = data_r;
        else
            dout = {!irqf, !rdy, !exc, done, dir, 3'b111};  // 2..0 undriven: read 1
    end
    assign dout_oe = (reg_rd && !a[1]) || dma_rd;

    // ---- the sequencer ------------------------------------------------------------
    task automatic clear_sticky();
        s_fm <= 1'b0; s_eom <= 1'b0; s_ude <= 1'b0; s_bnl <= 1'b0;
        s_nod <= 1'b0; s_ill <= 1'b0; s_por <= 1'b0;
    endtask

    task automatic to_exc();
        st <= S_EXC; exc <= 1'b1; rdy <= 1'b0; dir <= 1'b0; go <= 1'b0;
    endtask

    task automatic start_command();
        cur <= cmd_r;
        rdy <= 1'b0;
        exc <= 1'b0;
        dir <= 1'b0;
        go  <= 1'b0;
        tmr <= 24'd0;
        st  <= S_ACK;
    endtask

    task automatic dispatch();
        tmr <= 24'd0;
        case (ctype)
            C_STATUS: begin
                dir    <= 1'b1;
                sidx   <= 3'd0;
                data_r <= st0;
                st     <= S_SWAIT;
            end
            C_RSVD: begin
                s_ill <= 1'b1;
                to_exc();
            end
            default:
                if (ctype != C_SELECT && !cart_in)
                    to_exc();
                else if ((ctype == C_WRITE || ctype == C_WFM) && wprot)
                    to_exc();
                else begin
                    dir <= is_read;
                    st  <= S_POST;
                end
        endcase
    endtask

    always_ff @(posedge clk) begin
        // control register [H 12-6]
        if (w_ctl) begin
            c_rst <= din[7]; c_req <= din[6]; c_ien <= din[5]; c_dni <= din[4];
        end

        if (rst) begin
            c_rst <= 1'b0; c_req <= 1'b0; c_ien <= 1'b0; c_dni <= 1'b0;
            st <= S_HELD; tmr <= 24'd0;
            cmd_r <= 8'h00; cur <= 8'h00; data_r <= 8'h00; sidx <= 3'd0;
            rdy <= 1'b0; exc <= 1'b0; done <= 1'b1; dir <= 1'b0; go <= 1'b0;
            cnt <= 9'd0; ob_full <= 1'b0; ob <= 8'h00;
            clear_sticky();
        end else begin
            if (w_cmd)
                cmd_r <= din;

            // the drive side takes a byte for the tape
            if (ob_full && do_ready)
                ob_full <= 1'b0;

            // DMA go: clears DONE [S 22, G 13; the PROM polls DONE after it]
            if (w_go) begin
                go   <= 1'b1;
                done <= 1'b0;
            end

            if (c_rst) begin
                // RSTSAC: the processor and the drive held in reset [S 23]
                st <= S_HELD; tmr <= 24'd0;
                rdy <= 1'b0; exc <= 1'b0; dir <= 1'b0; go <= 1'b0;
                cnt <= 9'd0;
            end else begin
                if (tick && tmr != 24'hffffff)
                    tmr <= tmr + 24'd1;

                case (st)
                    S_HELD: begin
                        st  <= S_POC;
                        tmr <= 24'd0;
                    end
                    S_POC:
                        if (tick && tmr + 24'd1 >= 24'(T_POC)) begin
                            clear_sticky();
                            s_por <= 1'b1;
                            to_exc();
                        end
                    S_IDLE, S_EXC:
                        if (req_rise)
                            start_command();
                    S_ACK:
                        if (req_fall) begin
                            st <= S_DROP; tmr <= 24'd0;
                        end else if (tick && tmr + 24'd1 >= 24'(T_ACK)) begin
                            rdy <= 1'b1;
                            st  <= S_ACKD;
                        end
                    S_ACKD:
                        if (req_fall) begin
                            st <= S_DROP; tmr <= 24'd0;
                        end
                    S_DROP:
                        if (tick && tmr + 24'd1 >= 24'(T_RDYOFF)) begin
                            rdy <= 1'b0;
                            dispatch();
                        end
                    S_POST:
                        if (cmd_ready)
                            st <= S_RSP;
                    S_RSP:
                        if (rsp_valid) begin
                            case (rsp_code)
                                R_BLOCK:
                                    if (ctype == C_READ || ctype == C_WRITE) begin
                                        st  <= S_BLK;
                                        cnt <= 9'd0;
                                        rdy <= !go;
                                    end else begin
                                        st <= S_IDLE; rdy <= 1'b1; dir <= 1'b0;
                                    end
                                R_FM:
                                    if (is_read && go)
                                        st <= S_FMB;
                                    else begin
                                        s_fm <= 1'b1; to_exc();
                                    end
                                R_EOM: begin s_eom <= 1'b1; to_exc(); end
                                R_NOD: begin
                                    s_ude <= 1'b1; s_bnl <= 1'b1; s_nod <= 1'b1;
                                    to_exc();
                                end
                                R_UDE: begin s_ude <= 1'b1; to_exc(); end
                                R_OK: begin
                                    st <= S_IDLE; rdy <= 1'b1; dir <= 1'b0;
                                end
                                // ILL, and the one code left over
                                R_ILL, 3'd7: begin s_ill <= 1'b1; to_exc(); end
                            endcase
                        end
                    S_BLK: begin
                        if (go || w_go)
                            rdy <= 1'b0;
                        if (dma_byte) begin
                            cnt <= cnt + 9'd1;
                            if (dma_wr) begin
                                ob      <= din;
                                ob_full <= 1'b1;
                            end
                            if (tc) begin
                                // T/C ends the transfer: DONE (doc/sc499.md "DMA")
                                go   <= 1'b0;
                                done <= 1'b1;
                                st   <= S_FLUSH;
                            end else if (last)
                                // the block is over, the transfer is not: DMA go
                                // stays, and the next block moves when it is there
                                st   <= S_FLUSH;   // empties the last byte out
                        end else if (w_rstdma) begin
                            go <= 1'b0;
                            if (cnt != 9'd0)
                                st <= S_FLUSH;
                            else
                                rdy <= 1'b1;
                        end else if (req_rise && rdy && !go)
                            // a command ends the data phase [G 15; G 21 Fig 1-9]
                            start_command();
                    end
                    S_FLUSH:
                        // the rest of a block that DMA did not move: from the
                        // drive side and dropped (READ), or zeros to it (WRITE)
                        if (cnt == 9'd0 && !ob_full)
                            st <= S_RSP;
                        else if (flush_rd || flush_wr) begin
                            cnt <= cnt + 9'd1;
                            if (flush_wr) begin
                                ob      <= 8'h00;
                                ob_full <= 1'b1;
                            end
                        end
                    S_FMB:
                        // the byte moves (or DMA reset takes go away), and
                        // then the mark is reported as without a transfer
                        if (dma_byte || !go) begin
                            s_fm <= 1'b1;
                            to_exc();
                        end
                    S_SWAIT:
                        if (tick && tmr + 24'd1 >= 24'(T_STAT)) begin
                            rdy <= 1'b1;
                            st  <= S_SRDY;
                        end
                    S_SRDY:
                        if (req_rise) begin
                            rdy <= 1'b0;
                            st  <= S_SREQ;
                        end
                    S_SREQ:
                        if (req_fall) begin
                            tmr <= 24'd0;
                            if (sidx == 3'd5) begin
                                // the six bytes taken: status reported, so
                                // its events are cleared
                                clear_sticky();
                                dir <= 1'b0;
                                rdy <= 1'b1;
                                st  <= S_IDLE;
                            end else begin
                                sidx   <= sidx + 3'd1;
                                data_r <= sbyte(sidx + 3'd1);
                                st     <= S_SWAIT;
                            end
                        end
                    default: st <= S_POC;
                endcase
            end

            // DMA reset: the control register cleared, DONE set [S 22, G 13]
            if (w_rstdma) begin
                c_rst <= 1'b0; c_req <= 1'b0; c_ien <= 1'b0; c_dni <= 1'b0;
                done  <= 1'b1;
                go    <= 1'b0;
            end
        end
    end

endmodule

`default_nettype wire
