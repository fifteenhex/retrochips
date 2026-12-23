// omti8621.sv - the SMS OMTI 8621 Winchester/floppy controller BOARD, as
// its driver sees it on the AT bus: the four fixed-disk I/O ports, the
// command / data / status handshake, the completion interrupt and the
// DMA request. The board's own processor (a Z8 with SMS firmware) is not
// modelled: each command is handed to a "controller side" port that a
// host program plays (a disk image behind it), with the same signals as
// rtl/scsi/scsi_target.sv's host side, so one host bridge can serve both.
//
// Source: SMS "OMTI 8000 Series IBM PC AT Intelligent Data Controllers
// Reference Manual", 3001241 rev D, June 1986: the port map (Table 4-1,
// p. 4-2), the registers (Table 4-2, pp. 4-2..4-3), the protocol and its
// six states (section 4.3, pp. 4-3..4-4), the CDB (p. 5-1, the command
// table p. 5-2) and the status byte (p. 5-4). The Apollo DN3000 and
// DN3500 boot PROMs' drivers settle what the reference leaves open
// (doc/omti8621.md, "The PROM's driver").
//
// Ports (A1..A0):
//   0  read:  DATA IN    - a data word (C/D = 0) or the status byte (C/D = 1)
//      write: DATA OUT   - a data word (C/D = 0) or a command byte (C/D = 1)
//   1  read:  STATUS     - {1, 1, IREQ, DREQ, BSY, C/D, I/O, REQ}
//      write: RESET      - any value: reset the controller
//   2  read:  CONFIGURATION - the `jumpers` input as wired
//      write: SELECT     - any value: start a selection (only when idle)
//   3  read:  not answered (dout_oe = 0)
//      write: MASK       - bit 1 interrupt enable, bit 0 DMA enable
//
// A data word carries byte 0 of the stream in bits 7..0 and byte 1 in
// bits 15..8 (p. 4-2, "Data-In"; p. 5-6's sense word format). A wide
// (16-bit) access is honoured at port 0 only; elsewhere, and for command
// and status bytes, only bits 7..0 count.
//
// Timing: everything waits on the bus or the controller side at the core
// clock; three delays count `tick`s: SEL_TICKS (selection to C/D),
// REQ_TICKS (REQ off after each byte or word, before the next one is
// requested) and RESET_TICKS (a software reset; the reference's 100 us,
// p. 4-3). The defaults are for a 1 us tick.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module omti8621 #(
    parameter int unsigned SEL_TICKS   = 2,
    parameter int unsigned REQ_TICKS   = 1,
    parameter int unsigned RESET_TICKS = 100
) (
    input  var logic         clk,
    input  var logic         rst,         // RESET DRV
    input  var logic         tick,

    // AT bus, decoded
    input  var logic         cs,          // the board's four ports addressed (AEN low)
    input  var logic [1:0]   addr,        // SA1..SA0
    input  var logic         rd,          // one clock per -IOR cycle
    input  var logic         wr,          // one clock per -IOW cycle
    input  var logic         wide,        // a 16-bit cycle (SBHE with SA0 low)
    input  var logic [15:0]  din,
    output var logic [15:0]  dout,
    output var logic [1:0]   dout_oe,     // [1] SD15..8, [0] SD7..0
    output var logic         iocs16,      // -I/O CS16 asserted (port 0 decoded)
    output var logic         irq,         // IRQ14
    output var logic         drq,         // the DMA request (DRQ3 or DRQ7: doc)
    input  var logic         dack,        // -DACK asserted: rd/wr is a DMA cycle
    input  var logic [7:0]   jumpers,     // what the CONFIGURATION port returns

    // controller side: the command (as scsi_target's host side)
    output var logic         cmd_valid,   // held until cmd_ack
    output var logic [2:0]   cmd_id,      // the drive (CDB byte 1 bit 5)
    output var logic [2:0]   cmd_lun,     // the same
    output var logic [127:0] cmd_cdb,     // CDB byte 0 in bits 127..120
    output var logic [4:0]   cmd_len,     // 6, or 10 for COPY
    input  var logic         cmd_ack,
    // controller side: the response
    output var logic         rsp_ready,
    input  var logic         rsp_valid,
    input  var logic [1:0]   rsp_dir,     // 0 none, 1 data in (to the host), 2 data out
    input  var logic [31:0]  rsp_len,     // bytes
    input  var logic [7:0]   rsp_status,  // the status byte; bit 5 is replaced by the LUN
    // controller side: DATA IN bytes
    input  var logic         di_valid,
    input  var logic [7:0]   di_byte,
    output var logic         di_ready,
    // controller side: DATA OUT bytes
    output var logic         do_valid,
    output var logic [7:0]   do_byte,
    input  var logic         do_ready,

    output var logic         busy,        // BSY
    output var logic         bus_reset    // one clock: a software reset; drop the command
);

    typedef enum logic [3:0] {
        S_IDLE, S_RESET, S_SEL, S_CMD, S_HOST, S_RSP, S_DIN, S_DOUT, S_STAT
    } st_t;

    st_t         st;
    logic [15:0] dly;             // ticks left before the next step
    logic        inte, dmae, ireq;
    logic [3:0]  idx;             // CDB bytes taken
    logic [4:0]  clen;
    logic [15:0] wbuf;            // the data word: byte 0 in 7..0
    logic [1:0]  wn;              // bytes in it
    logic [31:0] rem;             // bytes still to pass between wbuf and the other side
    logic [7:0]  stat_b;

    wire dly_done = (dly == 16'd0);

    // ---- the status bits (Table 4-2, pp. 4-2..4-3) ------------------------

    wire bsy = (st != S_IDLE) && (st != S_RESET);
    wire cd  = (st == S_CMD) || (st == S_STAT);
    wire io  = (st == S_DIN) || (st == S_STAT);
    wire data_ph = (st == S_DIN) || (st == S_DOUT);
    logic req;
    always_comb
        unique case (st)
        S_CMD, S_STAT: req = dly_done;
        S_DIN:  req = dly_done && ((wn == 2'd2) || (wn != 2'd0 && rem == 32'd0));
        S_DOUT: req = dly_done && (wn == 2'd0) && (rem != 32'd0);
        default: req = 1'b0;
        endcase
    wire dreq = dmae && data_ph && req;
    wire [7:0] status = {2'b11, ireq, dreq, bsy, cd, io, req};

    // ---- the bus ------------------------------------------------------------

    wire p_rd  = cs && !dack && rd;
    wire p_wr  = cs && !dack && wr;
    wire d_rd  = dack && rd;
    wire d_wr  = dack && wr;
    wire w0    = wide && (addr == 2'd0);

    // a data word or byte taken by the host (DATA IN), by PIO or DMA
    wire take   = (st == S_DIN) && req && ((p_rd && addr == 2'd0) || (d_rd && dreq));
    wire take_w = take && (d_rd || w0);
    // a data word or byte given by the host (DATA OUT)
    wire give   = (st == S_DOUT) && req && ((p_wr && addr == 2'd0) || (d_wr && dreq));
    wire give_w = give && (d_wr || w0);
    // the status byte read (p. 4-4)
    wire stat_rd = (st == S_STAT) && req && p_rd && (addr == 2'd0);
    // a command byte (p. 4-4: byte mode, bits 7..0)
    wire cmd_wr  = (st == S_CMD) && req && p_wr && (addr == 2'd0);

    always_comb begin
        dout = 16'hffff;
        dout_oe = 2'b00;
        if (d_rd) begin
            dout = (wn == 2'd1) ? {8'h00, wbuf[7:0]} : wbuf;
            dout_oe = 2'b11;
        end else if (p_rd) begin
            unique case (addr)
            2'd0: begin
                if (st == S_STAT)
                    dout = {8'h00, stat_b};
                else if (st == S_DIN)
                    dout = (wn == 2'd1 && w0) ? {8'h00, wbuf[7:0]} : wbuf;
                dout_oe = {w0, 1'b1};
            end
            2'd1: begin dout = {8'hff, status};  dout_oe = 2'b01; end
            2'd2: begin dout = {8'hff, jumpers}; dout_oe = 2'b01; end
            default: ;                          // N/A (Table 4-1)
            endcase
        end
    end

    assign iocs16    = cs && (addr == 2'd0);
    assign irq       = ireq && inte;
    assign drq       = dreq;
    assign busy      = bsy;
    assign cmd_len   = clen;
    assign cmd_lun   = {2'b00, cmd_cdb[117]};
    assign cmd_id    = cmd_lun;
    assign rsp_ready = (st == S_RSP);
    assign di_ready  = (st == S_DIN) && (wn != 2'd2) && (rem != 32'd0) && !take;
    assign do_valid  = (st == S_DOUT) && (wn != 2'd0);
    assign do_byte   = wbuf[7:0];

    // STATUS: C/D and I/O, IREQ if INTE is set as it is entered (p. 4-2)
    task automatic go_status();
        ireq <= inte;
        dly <= 16'(REQ_TICKS);
        st <= S_STAT;
    endtask

    always_ff @(posedge clk) begin
        bus_reset <= 1'b0;
        if (rst) begin
            st <= S_IDLE;
            dly <= 16'd0;
            inte <= 1'b0; dmae <= 1'b0; ireq <= 1'b0;
            idx <= 4'd0; clen <= 5'd6;
            wbuf <= 16'h0000; wn <= 2'd0; rem <= 32'd0;
            stat_b <= 8'h00;
            cmd_valid <= 1'b0;
            cmd_cdb <= 128'd0;
        end else if (p_wr && addr == 2'd1) begin
            // RESET (p. 4-3): every status bit cleared, the command gone
            st <= S_RESET;
            dly <= 16'(RESET_TICKS);
            inte <= 1'b0; dmae <= 1'b0; ireq <= 1'b0;
            wn <= 2'd0; rem <= 32'd0;
            cmd_valid <= 1'b0;
            bus_reset <= 1'b1;
        end else begin
            if (tick && !dly_done)
                dly <= dly - 16'd1;

            if (p_wr && addr == 2'd3) begin
                inte <= din[1];
                dmae <= din[0];
                if (!din[1])
                    ireq <= 1'b0;
            end

            unique case (st)
            S_RESET: if (dly_done) st <= S_IDLE;

            // SELECT is answered only here (p. 4-4)
            S_IDLE: if (p_wr && addr == 2'd2) begin
                dly <= 16'(SEL_TICKS);
                st <= S_SEL;
            end
            // BSY first, then C/D, then REQ (p. 4-4)
            S_SEL: if (dly_done) begin
                idx <= 4'd0;
                clen <= 5'd6;
                cmd_cdb <= 128'd0;
                dly <= 16'(REQ_TICKS);
                st <= S_CMD;
            end

            S_CMD: if (cmd_wr) begin
                logic [4:0] n;
                cmd_cdb[127 - 8 * idx -: 8] <= din[7:0];
                // six bytes; COPY ($20) is the only ten-byte command
                // (p. 5-2; DEH p. 12-10)
                n = (idx == 4'd0) ? ((din[7:0] == 8'h20) ? 5'd10 : 5'd6) : clen;
                if (idx == 4'd0)
                    clen <= n;
                idx <= idx + 4'd1;
                if (5'(idx) + 5'd1 == n) begin
                    cmd_valid <= 1'b1;
                    st <= S_HOST;
                end else
                    dly <= 16'(REQ_TICKS);
            end

            S_HOST: if (cmd_ack) begin
                cmd_valid <= 1'b0;
                st <= S_RSP;
            end
            S_RSP: if (rsp_valid) begin
                wn <= 2'd0;
                rem <= rsp_len;
                if (rsp_len != 32'd0 && rsp_dir == 2'd1) begin
                    dly <= 16'(REQ_TICKS);
                    st <= S_DIN;
                end else if (rsp_len != 32'd0 && rsp_dir == 2'd2) begin
                    dly <= 16'(REQ_TICKS);
                    st <= S_DOUT;
                end else
                    go_status();
                // bits 7..6 and 4..0 are the controller side's; bit 5 is the
                // LUN of the command (p. 5-4)
                stat_b <= {rsp_status[7:6], cmd_cdb[117], rsp_status[4:0]};
            end

            S_DIN: begin
                logic [15:0] nb;
                logic [1:0]  nn;
                nb = wbuf; nn = wn;
                if (take_w)
                    nn = 2'd0;
                else if (take) begin
                    nb = {8'h00, wbuf[15:8]};
                    nn = wn - 2'd1;
                end
                if (di_ready && di_valid) begin
                    if (nn == 2'd0) nb[7:0] = di_byte;
                    else            nb[15:8] = di_byte;
                    nn = nn + 2'd1;
                    rem <= rem - 32'd1;
                end
                wbuf <= nb;
                wn <= nn;
                if (take) begin
                    if (rem == 32'd0 && nn == 2'd0)
                        go_status();
                    else
                        dly <= 16'(REQ_TICKS);
                end
            end

            S_DOUT: begin
                if (give) begin
                    wbuf <= din;
                    if (give_w && rem != 32'd1) begin
                        wn <= 2'd2;
                        rem <= rem - 32'd2;
                    end else begin
                        wn <= 2'd1;
                        rem <= rem - 32'd1;
                    end
                    dly <= 16'(REQ_TICKS);
                end else if (wn != 2'd0 && do_ready) begin
                    wbuf <= {8'h00, wbuf[15:8]};
                    wn <= wn - 2'd1;
                    if (wn == 2'd1 && rem == 32'd0)
                        go_status();
                end
            end

            // the status byte read ends the command (p. 4-4)
            S_STAT: if (stat_rd) begin
                ireq <= 1'b0;
                st <= S_IDLE;
            end
            default: st <= S_IDLE;
            endcase
        end
    end


    // the LUN bit of the status byte is the board's own (p. 5-4)
    wire unused = rsp_status[5];

endmodule

`default_nettype wire
