// mb87030.sv - the Fujitsu MB87030 SPC (SCSI Protocol Controller) as an
// initiator: the chip on HP's 98265A SCSI card for the 9000/300.
//
// Sources: the MB87030 User's Manual (Fujitsu, May 1986; in
// /workspace/files/hp300-refs/datasheets): the registers (chapter 4) and
// the Select command's timing (4.3.2); the HP 340 boot ROM (BOOTROM Rev.
// C1), whose SCSI self-test and disk search were run against a C model to
// learn which parts of the chip it uses (doc/mb87030.md). MAME's
// machine/mb87030.cpp was read as a cross-check only: UNVERIFIED (MAME).
//
// What it does: the registers, the Select command (arbitration when SCTL
// enables it, selection with ATN, the supervisory time of TCH:TCM, the
// time-out and its termination by INTS bit 2), Set/Reset ATN, the Transfer
// command in program mode (DREG) or DMA mode (DREQ/DACK) through the
// eight-byte buffer, with service required on a phase mismatch and ACK
// left asserted on the last MESSAGE IN byte, manual transfer (Set/Reset
// ACK/REQ, the byte through TEMP), RST out and in, disconnection and the
// bus free interrupt. Not modelled (doc: gaps): the target role and
// reselection, synchronous transfer, parity checking (SERR reads 0),
// diagnostic mode (SDGC is stored), MBC (reads 0), Transfer Pause (taken
// as Transfer), intercept transfer.
//
// The bus: one register access is one clock of `rd` or `wr` (the reads of
// DREG take a byte out of the buffer on that clock); `dout` follows `a`.
// `clk_en` is the chip's CLK (8 MHz on the 98265A): the select timings
// count it. `hrst` is the chip's /RST pin (the card's reset): everything
// but BDID back to its reset value, SCTL with Reset & Disable set.
//
// Pins: `*_n` are line levels (0 = asserted); `*_pull` = 1 asserts.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module mb87030 #(
    parameter int unsigned DESKEW = 4      // clocks of data before ACK
) (
    input  var logic         clk,
    input  var logic         rst,        // power on
    input  var logic         clk_en,     // the chip's CLK
    input  var logic         hrst,       // the /RST pin

    // the MPU side
    input  var logic         rd,
    input  var logic         wr,
    input  var logic [3:0]   a,
    input  var logic [7:0]   din,
    output var logic [7:0]   dout,
    output var logic         intr,

    // the DMA side (one byte a clock of dack)
    output var logic         dreq,
    input  var logic         dack,
    input  var logic [7:0]   dack_din,
    output var logic [7:0]   dack_dout,

    // SCSI bus
    input  var logic [7:0]   db_n,
    input  var logic         dbp_n,
    input  var logic         bsy_n,
    input  var logic         sel_n,
    input  var logic         atn_n,
    input  var logic         req_n,
    input  var logic         ack_n,
    input  var logic         cd_n,
    input  var logic         io_n,
    input  var logic         msg_n,
    input  var logic         rst_n,
    output var logic [7:0]   db_pull,
    output var logic         dbp_pull,
    output var logic         bsy_pull,
    output var logic         sel_pull,
    output var logic         atn_pull,
    output var logic         ack_pull,
    output var logic         rst_pull
);
    // ---- registers (manual chapter 4) ------------------------------------
    localparam logic [3:0] R_BDID = 4'd0, R_SCTL = 4'd1, R_SCMD = 4'd2, R_TMOD = 4'd3,
                           R_INTS = 4'd4, R_PSNS = 4'd5, R_SSTS = 4'd6, R_SERR = 4'd7,
                           R_PCTL = 4'd8, R_MBC  = 4'd9, R_DREG = 4'd10, R_TEMP = 4'd11,
                           R_TCH  = 4'd12, R_TCM = 4'd13, R_TCL = 4'd14, R_EXBF = 4'd15;

    logic [2:0]  bdid;
    logic [7:0]  sctl, scmd, tmod, ints, sdgc, temp, exbf;
    logic [7:0]  pctl;
    logic [23:0] tc;
    logic [7:0]  fifo [8];
    logic [3:0]  fcnt;

    // ---- the bus, sampled ---------------------------------------------------
    localparam int NIN = 17;
    wire  [NIN-1:0] pin_raw = ~{db_n, bsy_n, sel_n, atn_n, req_n, ack_n, cd_n, io_n, msg_n, rst_n};
    logic [NIN-1:0] pin;
    for (genvar i = 0; i < NIN; i++) begin : g_sync
        rc_sync u (.clk, .rst, .tick(1'b1), .pin(pin_raw[i]),
                   .level(), .now(pin[i]), .rise(), .fall());
    end
    wire [7:0] s_db  = pin[16:9];
    wire       s_bsy = pin[8];
    wire       s_sel = pin[7];
    wire       s_atn = pin[6];
    wire       s_req = pin[5];
    wire       s_ack = pin[4];
    wire       s_cd  = pin[3];
    wire       s_io  = pin[2];
    wire       s_msg = pin[1];
    wire       s_rst = pin[0];
    wire [2:0] s_ph  = {s_msg, s_cd, s_io};
    wire       unused_p = dbp_n;

    // ---- the sequencer ---------------------------------------------------------
    typedef enum logic [3:0] {
        Q_IDLE, Q_FREE, Q_ARB, Q_SEL, Q_SELW, Q_SELTO, Q_SELEND,
        Q_XREQ, Q_XOUT, Q_XACK, Q_XEND, Q_XDRAIN
    } q_t;
    q_t          q;
    logic        conn;            // connected as the initiator
    logic        o_bsy, o_sel, o_atn, o_ack, o_den, o_rst;
    logic [7:0]  o_db;
    logic        prog;            // this Transfer is program mode
    logic        x_dir;           // ... and its direction: 1 = in (PCTL's I/O bit)
    logic        held;            // ACK left on the last MESSAGE IN byte
    logic [7:0]  tin;             // the data lines at the target's REQ (an input phase)
    logic        bf_q;            // the bus free interrupt's condition, last clock
    logic [3:0]  rst_q;           // our own RST out, the last clocks (the sampler's delay)
    logic [23:0] cnt;             // CLK periods counted
    logic [4:0]  dly;

    wire disabled = sctl[7];
    wire bus_free = !s_bsy && !s_sel;
    wire n_zero   = tc[23:8] == 16'd0;

    // the buffer
    wire f_empty = fcnt == 4'd0;
    wire f_full  = fcnt == 4'd8;
    logic        f_push, f_pop;
    logic [7:0]  f_in;

    // MPU strobes
    wire w_dreg = wr && a == R_DREG;
    wire r_dreg = rd && a == R_DREG;
    wire in_ph  = s_io;                      // DATA IN, STATUS, MESSAGE IN
    wire xfer   = q == Q_XREQ || q == Q_XOUT || q == Q_XACK || q == Q_XEND || q == Q_XDRAIN;
    wire sel_on = q == Q_FREE || q == Q_ARB || q == Q_SEL || q == Q_SELW || q == Q_SELTO || q == Q_SELEND;

    // DMA: the buffer's other door
    // (the direction is the transfer's, latched when the Transfer command
    // was given: the bus may be in another phase by the time the DMA looks,
    // and after a service required interrupt on an input transfer the SPC
    // keeps handing the bytes already in the buffer to the DMA, Q_XDRAIN)
    wire   x_in      = x_dir;
    assign dreq      = xfer && !prog && (x_in ? !f_empty : !f_full);
    wire   d_take    = dack && dreq &&  x_in;
    wire   d_give    = dack && dreq && !x_in;
    assign dack_dout = fifo[0];

    // ---- the read side ---------------------------------------------------------
    wire [7:0] ssts = {conn, 1'b0, (q != Q_IDLE), xfer, s_rst, (tc == 24'd0), f_full, f_empty};
    wire [7:0] psns = {s_req, s_ack, s_atn, s_sel, s_bsy, s_msg, s_cd, s_io};
    always_comb begin
        unique case (a)
            R_BDID: dout = 8'd1 << bdid;
            R_SCTL: dout = sctl;
            R_SCMD: dout = {5'd0, scmd[2:0]};     // the command code, RST Out and Intercept are write only
            R_TMOD: dout = tmod;
            R_INTS: dout = ints;
            R_PSNS: dout = psns;
            R_SSTS: dout = ssts;
            R_SERR: dout = 8'h00;
            R_PCTL: dout = pctl;
            R_MBC:  dout = 8'h00;
            R_DREG: dout = fifo[0];
            R_TEMP: dout = (conn && s_io) ? tin : temp;
            R_TCH:  dout = tc[23:16];
            R_TCM:  dout = tc[15:8];
            R_TCL:  dout = tc[7:0];
            default: dout = exbf;
        endcase
    end
    assign intr = (sctl[0] && ints != 8'd0) || ints[0];

    // ---- the buffer ------------------------------------------------------------
    always_comb begin
        f_push = 1'b0; f_pop = 1'b0; f_in = din;
        if (w_dreg && !f_full) f_push = 1'b1;
        if (d_give)            begin f_push = 1'b1; f_in = dack_din; end
        if (r_dreg && !f_empty) f_pop = 1'b1;
        if (d_take)             f_pop = 1'b1;
        if (q == Q_XREQ && s_req && in_ph && s_ph == pctl[2:0] && tc != 24'd0 && !f_full && conn)
            begin f_push = 1'b1; f_in = s_db; end
        if (q == Q_XREQ && s_req && !in_ph && s_ph == pctl[2:0] && tc != 24'd0 && !f_empty && conn)
            f_pop = 1'b1;
    end

    // ---- everything ------------------------------------------------------------
    task automatic release_bus();
        o_bsy <= 1'b0; o_sel <= 1'b0; o_ack <= 1'b0; o_den <= 1'b0; o_atn <= 1'b0;
        held <= 1'b0;
    endtask

    always_ff @(posedge clk) begin
        if (rst || hrst) begin
            if (rst) bdid <= 3'd0;
            sctl <= 8'h80; scmd <= 8'h00; tmod <= 8'h00; ints <= 8'h00; sdgc <= 8'h00;
            temp <= 8'h00; exbf <= 8'h00; pctl <= 8'h00; tc <= '0; fcnt <= '0;
            for (int i = 0; i < 8; i++) fifo[i] <= 8'h00;
            q <= Q_IDLE; conn <= 1'b0; prog <= 1'b0; x_dir <= 1'b0; bf_q <= 1'b0; cnt <= '0; dly <= '0;
            o_bsy <= 1'b0; o_sel <= 1'b0; o_atn <= 1'b0; o_ack <= 1'b0; o_den <= 1'b0;
            o_rst <= 1'b0; o_db <= 8'h00; held <= 1'b0; rst_q <= '0; tin <= 8'h00;
        end else begin
            // the buffer
            if (f_pop) begin
                for (int i = 0; i < 7; i++) fifo[i] <= fifo[i + 1];
                fifo[7] <= 8'h00;
            end
            if (f_push) fifo[f_pop ? 3'(fcnt - 4'd1) : fcnt[2:0]] <= f_in;
            fcnt <= fcnt + {3'd0, f_push} - {3'd0, f_pop};

            // register writes
            if (wr) unique case (a)
                R_BDID: bdid <= din[2:0];
                R_SCTL: sctl <= din;
                R_SCMD: scmd <= din;
                R_TMOD: tmod <= din;
                R_INTS: ints <= ints & ~din;
                R_PSNS: sdgc <= din;
                R_PCTL: pctl <= din & 8'h87;
                R_TEMP: temp <= din;
                R_TCH:  tc[23:16] <= din;
                R_TCM:  tc[15:8]  <= din;
                R_TCL:  tc[7:0]   <= din;
                R_EXBF: exbf <= din;
                default: ;
            endcase

            o_rst <= scmd[4] && !disabled;
            // TEMP in an input phase: the byte the target offers with REQ,
            // kept after REQ goes (the manual transfer reads it after ACK)
            if (s_req && s_io) tin <= s_db;
            rst_q <= {rst_q[2:0], o_rst};

            // the bus free interrupt: PCTL bit 7 and a free bus, not connected
            bf_q <= pctl[7] && !disabled && !conn && bus_free;
            if (pctl[7] && !disabled && !conn && bus_free && !bf_q)
                ints[5] <= 1'b1;

            unique case (q)
                Q_IDLE: ;

                // wait for BUS FREE, then TWAIT = (TCL + 6) CLKs
                Q_FREE: if (!bus_free) cnt <= '0;
                    else if (clk_en) begin
                        cnt <= cnt + 24'd1;
                        if (cnt >= {16'd0, tc[7:0]} + 24'd6) begin
                            cnt <= '0;
                            if (sctl[4]) begin
                                o_bsy <= 1'b1; o_db <= 8'd1 << bdid; o_den <= 1'b1;
                                q <= Q_ARB;
                            end else begin
                                o_db <= temp; o_den <= 1'b1; o_sel <= 1'b1;
                                q <= Q_SEL;
                            end
                        end
                    end

                // ARBITRATION: TARB = 32 CLKs, then the highest ID wins
                Q_ARB: if (clk_en) begin
                    cnt <= cnt + 24'd1;
                    if (cnt == 24'd31) begin
                        cnt <= '0;
                        if ((s_db & ~((8'd2 << bdid) - 8'd1)) != 8'd0) begin
                            o_bsy <= 1'b0; o_den <= 1'b0; q <= Q_FREE;   // lost: try again
                        end else begin
                            o_sel <= 1'b1; q <= Q_SEL;
                        end
                    end
                end

                // SELECTION: TEMP on the bus with SEL (and ATN); let BSY go
                Q_SEL: if (clk_en) begin
                    cnt <= cnt + 24'd1;
                    if (cnt == 24'd1) o_db <= temp;
                    if (cnt == 24'd3) begin
                        o_bsy <= 1'b0; cnt <= '0; dly <= '0; q <= Q_SELW;
                    end
                end

                // wait for the target's BSY: TsL = (N x 256 + 15) x 2 CLKs,
                // N = TCH:TCM; none when N is 0 (manual 4.3.2 (2) d)
                // (our own BSY, let go, takes the sampler a few clocks to leave)
                Q_SELW: begin
                    if (dly != 5'd31) dly <= dly + 5'd1;
                    if (s_bsy && dly >= 5'd4) begin
                        cnt <= '0; q <= Q_SELEND;
                    end else if (wr && a == R_INTS && din[2]) begin
                        q <= Q_IDLE; release_bus();                   // terminated
                    end else if (clk_en && !n_zero) begin
                        cnt <= cnt + 24'd1;
                        if (cnt + 24'd1 >= ({tc[23:8], 8'd0} + 24'd15) << 1) begin
                            ints[2] <= 1'b1; tc <= '0; q <= Q_SELTO;
                        end
                    end
                end

                // timed out: held until INTS bit 2 is reset (manual 4.3.2 b)
                Q_SELTO: if (wr && a == R_INTS && din[2]) begin
                    if (s_bsy) begin cnt <= '0; q <= Q_SELEND; end
                    else begin q <= Q_IDLE; release_bus(); end
                end

                // selected: SEL and the data go, connected
                Q_SELEND: if (clk_en) begin
                    o_sel <= 1'b0; o_den <= 1'b0;
                    conn <= 1'b1; ints[4] <= 1'b1; q <= Q_IDLE;
                end

                // TRANSFER: one byte a REQ
                Q_XREQ: if (tc == 24'd0) begin
                    q <= Q_XEND;
                end else if (s_req) begin
                    if (s_ph != pctl[2:0]) begin
                        // service required; an input transfer by DMA goes on
                        // until the buffer is empty (the manual, 4.11 (5) b)
                        ints[3] <= 1'b1;
                        q <= (pctl[0] && !prog && !f_empty) ? Q_XDRAIN : Q_IDLE;
                    end else if (in_ph) begin
                        if (!f_full) begin o_ack <= 1'b1; q <= Q_XACK; end
                    end else if (!f_empty) begin
                        o_db <= fifo[0]; o_den <= 1'b1; dly <= '0; q <= Q_XOUT;
                    end
                end
                Q_XOUT: begin
                    dly <= dly + 5'd1;
                    if (dly == 5'(DESKEW)) begin o_ack <= 1'b1; q <= Q_XACK; end
                end
                Q_XACK: if (!s_req) begin
                    tc <= tc - 24'd1;
                    if (in_ph && s_msg && s_cd && tc == 24'd1) begin
                        held <= 1'b1; q <= Q_XEND;                   // ACK stays on
                    end else begin
                        o_ack <= 1'b0; o_den <= 1'b0; q <= Q_XREQ;
                    end
                end
                // an input transfer lasts until the MPU or the DMA has
                // taken the last byte out of the buffer (the boot ROM
                // reads DREG while SSTS says the transfer is in progress)
                Q_XEND: if (!pctl[0] || f_empty) begin
                    ints[4] <= 1'b1; q <= Q_IDLE;
                end
                Q_XDRAIN: if (f_empty) q <= Q_IDLE;

                default: q <= Q_IDLE;
            endcase

            // commands (stored but not carried out while disabled)
            if (wr && a == R_SCMD && !disabled) begin
                unique case (din[7:5])
                    3'd0: if (sel_on && (q == Q_FREE)) q <= Q_IDLE;      // Bus Release
                    3'd1: if (!conn && q == Q_IDLE) begin                 // Select
                        q <= Q_FREE; cnt <= '0;
                    end
                    3'd2: o_atn <= 1'b0;                                  // Reset ATN
                    3'd3: o_atn <= 1'b1;                                  // Set ATN
                    3'd4, 3'd5: if (conn && !xfer) begin                  // Transfer (Pause)
                        prog <= din[2]; x_dir <= pctl[0]; q <= Q_XREQ;
                    end
                    3'd6: begin                                           // Reset ACK/REQ
                        o_ack <= 1'b0; held <= 1'b0;
                        if (!xfer) o_den <= 1'b0;
                    end
                    default: if (conn && !xfer) begin                     // Set ACK/REQ
                        o_ack <= 1'b1;
                        if (!s_io) begin o_db <= temp; o_den <= 1'b1; end
                    end
                endcase
                if (din[4]) begin                                         // RST out
                    conn <= 1'b0; q <= Q_IDLE; release_bus();
                end
            end

            // control reset: the transfer logic
            if (wr && a == R_SCTL && din[6]) begin
                fcnt <= '0;
                if (xfer) q <= Q_IDLE;
                o_ack <= 1'b0; o_den <= conn ? 1'b0 : o_den;
                ints[1] <= 1'b0;
            end

            // a SCSI bus reset from elsewhere: every command and connection gone
            if (s_rst && !o_rst && rst_q == 4'd0 && !disabled) begin
                ints[0] <= 1'b1;
                conn <= 1'b0; q <= Q_IDLE; release_bus();
            end

            // the target let go: disconnected
            if (conn && !s_bsy && !s_sel && !disabled) begin
                conn <= 1'b0; ints[5] <= 1'b1;
                q <= Q_IDLE; release_bus();
            end

            if (disabled) begin
                q <= Q_IDLE; conn <= 1'b0; release_bus();
            end
        end
    end

    assign db_pull  = o_den ? o_db : 8'h00;
    assign dbp_pull = o_den && !(^o_db);          // odd parity
    assign bsy_pull = o_bsy;
    assign sel_pull = o_sel;
    assign atn_pull = o_atn;
    assign ack_pull = o_ack;
    assign rst_pull = o_rst;

    wire _unused = &{1'b0, unused_p, held, sdgc, s_ack, scmd[7:5], scmd[3]};

endmodule

`default_nettype wire
