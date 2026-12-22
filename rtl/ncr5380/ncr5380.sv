// ncr5380.sv - NCR 5380 / 53C80 SCSI interface chip.
//
// Source: NCR 5380-53C80 SCSI Interface Chip Design Manual, SP-1051,
// March 1986 (doc/ncr5380.md gives the page for every register bit and
// rule, and lists what is modelled without a document).
//
// The 5380 is a latch for every SCSI signal plus four pieces of hardware:
// arbitration, the selection/reselection detector, the DMA handshake
// (REQ/ACK driven automatically against DRQ, /DACK and /EOP) and the
// interrupt conditions. Everything else is software writing bits.
//
// One clock. The real part is clockless (p. 18: its delays are gate
// delays); here the three delays it has are counted in `tick`s: the bus
// free filter (BUS_FREE, 400 ns, p. 18), the bus settle delay before a
// selection or a loss of BSY is believed (SETTLE, 400 ns, pp. 19 and 22)
// and the data set-up before REQ when sending as a target (DESKEW, 60 ns
// minimum, p. 27 T13). The defaults are for `tick` tied high at 77 MHz.
//
// CPU port: a register access happens on the clock on which `cs` is high
// (`rd` = 1 a read). A read's side effects -- the parity check of a
// Current SCSI Data read, the clearing done by a read of port 7 -- happen
// on that clock; `dout` is valid during it.
//
// DMA port: the chip's own, as the pins have it (p. 6). `dack` is /DACK
// asserted (a level); `dma_rd` / `dma_wr` are one-clock strobes, each
// the end of the /IOR or /IOW of one /DACK cycle (a byte moved); the
// handshake goes on when /DACK is released too, unless in block mode,
// where it stays asserted (p. 13 BLOCK MODE DMA). `dma_dout`
// is the Input Data Register, `dma_din` is taken into the Output Data
// Register on `dma_wr`. `eop` is /EOP asserted, sampled with a strobe
// for END OF DMA and watched for an edge for the interrupt. A machine's
// pseudo-DMA (a Mac's or a Sun-3's processor access decoded into
// /DACK) belongs to the machine, in front of this port.
//
// SCSI pins: `*_n` inputs are the line levels (0 = asserted); `*_pull`
// outputs are 1 when this chip asserts the line (open collector, p. 8).
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module ncr5380 #(
    // the CMOS 53C80's two changes that software sees (p. 54): Last Byte
    // Sent in TCR bit 7, and no ACK after an EOP in initiator receive
    // until Start DMA Initiator Receive is written again
    parameter bit          NCR53C80 = 1'b0,
    parameter int unsigned BUS_FREE = 32,
    parameter int unsigned SETTLE   = 32,
    parameter int unsigned DESKEW   = 5
) (
    input  var logic       clk,
    input  var logic       rst,         // /RESET asserted
    input  var logic       tick,        // the delay counters' time base

    // CPU port
    input  var logic       cs,
    input  var logic       rd,          // 1 = read (/IOR), 0 = write (/IOW)
    input  var logic [2:0] a,
    input  var logic [7:0] din,
    output var logic [7:0] dout,
    output var logic       dout_oe,

    // DMA port
    input  var logic       dack,        // /DACK asserted
    input  var logic       dma_rd,      // end of a /DACK /IOR cycle
    input  var logic       dma_wr,      // end of a /DACK /IOW cycle
    input  var logic [7:0] dma_din,
    output var logic [7:0] dma_dout,
    input  var logic       eop,         // /EOP asserted
    output var logic       drq,
    output var logic       ready,
    output var logic       irq,

    // SCSI bus
    input  var logic [7:0] db_n,
    input  var logic       dbp_n,
    input  var logic       bsy_n,
    input  var logic       sel_n,
    input  var logic       atn_n,
    input  var logic       req_n,
    input  var logic       ack_n,
    input  var logic       cd_n,
    input  var logic       io_n,
    input  var logic       msg_n,
    input  var logic       rst_n,
    output var logic [7:0] db_pull,
    output var logic       dbp_pull,
    output var logic       bsy_pull,
    output var logic       sel_pull,
    output var logic       atn_pull,
    output var logic       req_pull,
    output var logic       ack_pull,
    output var logic       cd_pull,
    output var logic       io_pull,
    output var logic       msg_pull,
    output var logic       rst_pull
);

    localparam int CW = 10;
    localparam logic [CW-1:0] C_FREE   = CW'(BUS_FREE);
    localparam logic [CW-1:0] C_SETTLE = CW'(SETTLE);
    localparam logic [CW-1:0] C_DESKEW = CW'(DESKEW);

    // ---- SCSI inputs, asserted = 1 ---------------------------------------

    localparam int NIN = 18;
    wire  [NIN-1:0] pin_raw = ~{dbp_n, db_n, bsy_n, sel_n, atn_n, req_n,
                                ack_n, cd_n, io_n, msg_n, rst_n};
    logic [NIN-1:0] pin;
    for (genvar i = 0; i < NIN; i++) begin : g_sync
        rc_sync u (.clk, .rst, .tick(1'b1), .pin(pin_raw[i]),
                   .level(), .now(pin[i]), .rise(), .fall());
    end
    wire       s_dbp = pin[17];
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

    // odd parity over DB7..0 and DBP (p. 8)
    wire par_ok = ^{s_db, s_dbp};

    // ---- registers --------------------------------------------------------

    logic [7:0] odr, idr, ser, mr;
    logic [3:0] tcr;
    logic       icr_rst, icr_test, icr_diff, icr_ack, icr_bsy, icr_sel,
                icr_atn, icr_dbus;
    logic       aip, la;
    logic       irq_r, par_err, busy_err, end_dma;

    wire mr_block  = mr[7];
    wire mr_target = mr[6];
    wire mr_parchk = mr[5];
    wire mr_parint = mr[4];
    wire mr_eopint = mr[3];
    wire mr_monbsy = mr[2];
    wire mr_dma    = mr[1];
    wire mr_arb    = mr[0];

    // the phase lines against TCR bits 2..0 (p. 16 PHASE MATCH)
    wire phase_match = ({s_msg, s_cd, s_io} == tcr[2:0]);

    // ---- the DMA handshake ------------------------------------------------

    typedef enum logic [1:0] { OP_NONE, OP_SEND, OP_TRECV, OP_IRECV } op_t;
    typedef enum logic [2:0] {
        D_IDLE,     // nothing to do (or done after an EOP)
        D_WDACK,    // send: waiting for the DMA to write a byte
        D_SETUP,    // target send: data set-up, then REQ
        D_WACK,     // target: REQ out, waiting for ACK
        D_WREQ,     // initiator: waiting for REQ in the right phase
        D_WREQOFF,  // initiator: ACK out, waiting for REQ to go
        D_HOLD,     // receive: byte latched, waiting for the DMA to take it
        D_LAST      // target send: last byte, waiting for ACK to go
    } dst_t;

    op_t           op;
    dst_t          dst;
    logic          drq_r, dma_ack, dma_req, stop, taken, lbs;
    logic [CW-1:0] dcnt;

    wire strobe = dma_rd || dma_wr;
    // a byte is over at the end of its /DACK in normal mode, at the end of
    // its /IOR or /IOW in block mode, where /DACK stays asserted (p. 13)
    wire byte_end = taken && (mr_block || !dack);

    // ---- the time-based detectors ----------------------------------------

    logic [CW-1:0] free_cnt, sel_cnt, bsy_cnt;
    wire sel_cond = s_sel && !s_bsy && ((s_db & ser) != 8'h00);
    wire sel_fire = sel_cond && tick && (sel_cnt == C_SETTLE - CW'(1));
    wire bus_free = (free_cnt == C_FREE);
    wire bsy_gone = mr_monbsy && (bsy_cnt == C_SETTLE);

    always_ff @(posedge clk) begin
        if (rst || s_bsy || s_sel)
            free_cnt <= '0;
        else if (tick && free_cnt != C_FREE)
            free_cnt <= free_cnt + CW'(1);
        if (rst || !sel_cond)
            sel_cnt <= '0;
        else if (tick && sel_cnt != C_SETTLE)
            sel_cnt <= sel_cnt + CW'(1);
        if (rst || s_bsy)
            bsy_cnt <= '0;
        else if (tick && bsy_cnt != C_SETTLE)
            bsy_cnt <= bsy_cnt + CW'(1);
    end

    // ---- edges --------------------------------------------------------------

    // RST on the bus or ASSERT RST: an interrupt on the way in, and the
    // chip held reset (except the interrupt latch and ASSERT RST) while
    // it lasts (pp. 12, 21, 23)
    wire  rst_cond = s_rst || icr_rst;
    logic rst_q, req_q, eop_q;
    always_ff @(posedge clk) begin
        rst_q <= rst_cond;
        req_q <= s_req;
        eop_q <= eop;
    end
    wire rst_rise = rst_cond && !rst_q && !rst;
    wire req_rise = s_req && !req_q;
    wire eop_rise = eop && !eop_q;

    // ---- CPU access decode ------------------------------------------------

    wire wr_en = cs && !rd;
    wire rd_en = cs && rd;
    wire w_odr = wr_en && a == 3'd0;
    wire w_icr = wr_en && a == 3'd1;
    wire w_mr  = wr_en && a == 3'd2;
    wire w_tcr = wr_en && a == 3'd3;
    wire w_ser = wr_en && a == 3'd4;
    wire w_sds = wr_en && a == 3'd5;     // Start DMA Send
    wire w_str = wr_en && a == 3'd6;     // Start DMA Target Receive
    wire w_sir = wr_en && a == 3'd7;     // Start DMA Initiator Receive
    wire r_csd = rd_en && a == 3'd0;     // Current SCSI Data
    wire r_rpi = rd_en && a == 3'd7;     // Reset Parity/Interrupt

    // ---- interrupt sources (combinational, true on the clock they latch) --

    // a received parity error, where the chip checks (pp. 10, 11, 19, 21)
    logic par_hit;
    // EOP while in DMA mode (p. 20); the strobe case also sets END OF DMA
    wire  eop_hit  = mr_dma && (eop_rise || (strobe && eop));
    // REQ arriving in the wrong phase while in DMA mode (p. 22)
    wire  pm_hit   = mr_dma && req_rise && !phase_match;
    wire  bsy_hit  = bsy_gone && !busy_err;
    wire  irq_set  = rst_rise || sel_fire || (par_hit && mr_parint && mr_parchk) ||
                     (eop_hit && mr_eopint) || pm_hit || bsy_hit;

    always_ff @(posedge clk) begin
        if (rst)
            irq_r <= 1'b0;
        else if (irq_set)
            irq_r <= 1'b1;
        else if (r_rpi)
            irq_r <= 1'b0;
    end

    // ---- registers and the DMA engine -----------------------------------

    always_comb begin
        par_hit = 1'b0;
        if (mr_parchk && !rst_cond) begin
            if (r_csd && !par_ok) par_hit = 1'b1;
            if (sel_fire && !par_ok) par_hit = 1'b1;
            if (op == OP_IRECV && dst == D_WREQ && s_req && phase_match &&
                !(NCR53C80 && stop) && !par_ok) par_hit = 1'b1;
            if (op == OP_TRECV && dst == D_WACK && dma_req && s_ack && !par_ok) par_hit = 1'b1;
        end
    end

    // DMA mode leaves when written 0, and on a loss of BSY (p. 16)
    task automatic dma_off();
        op <= OP_NONE;
        dst <= D_IDLE;
        drq_r <= 1'b0;
        dma_ack <= 1'b0;
        dma_req <= 1'b0;
        stop <= 1'b0;
        taken <= 1'b0;
        lbs <= 1'b0;
        end_dma <= 1'b0;
    endtask

    always_ff @(posedge clk) begin
        if (rst || rst_cond) begin
            odr <= 8'h00; idr <= 8'h00; ser <= 8'h00; mr <= 8'h00; tcr <= 4'h0;
            icr_test <= 1'b0; icr_diff <= 1'b0; icr_ack <= 1'b0; icr_bsy <= 1'b0;
            icr_sel <= 1'b0; icr_atn <= 1'b0; icr_dbus <= 1'b0;
            aip <= 1'b0; la <= 1'b0; par_err <= 1'b0; busy_err <= 1'b0;
            dcnt <= '0;
            dma_off();
            // ASSERT RST survives everything but /RESET (p. 23)
            if (rst)
                icr_rst <= 1'b0;
            else if (w_icr)
                icr_rst <= din[7];
        end else begin
            // ---- CPU writes ----
            if (w_odr) odr <= din;
            if (w_icr) begin
                icr_rst  <= din[7];
                icr_test <= din[6];
                icr_diff <= din[5];
                icr_ack  <= din[4];
                icr_bsy  <= din[3];
                icr_sel  <= din[2];
                icr_atn  <= din[1];
                icr_dbus <= din[0];
            end
            if (w_mr) begin
                // DMA MODE needs BSY (p. 14 note)
                mr <= {din[7:2], din[1] && s_bsy, din[0]};
            end
            if (w_tcr) tcr <= din[3:0];
            if (w_ser) ser <= din;

            // ---- arbitration (p. 18) ----
            if (!mr_arb || (w_mr && !din[0])) begin
                aip <= 1'b0;
                la <= 1'b0;
            end else begin
                if (!aip && bus_free)
                    aip <= 1'b1;
                if (aip && s_sel && !icr_sel)
                    la <= 1'b1;
            end

            // ---- status latches ----
            if (par_hit)
                par_err <= 1'b1;
            else if (r_rpi)
                par_err <= 1'b0;
            if (bsy_gone)
                busy_err <= 1'b1;
            else if (r_rpi)
                busy_err <= 1'b0;

            // ---- the DMA port ----
            if (dma_wr)
                odr <= dma_din;
            if (strobe) begin
                drq_r <= 1'b0;
                taken <= 1'b1;
                if (eop && mr_dma) begin
                    end_dma <= 1'b1;
                    stop <= 1'b1;
                end
            end

            if (mr_dma && !(w_mr && !(din[1] && s_bsy))) begin
                // a start register: the operation, from its first step
                if (w_sds || w_str || w_sir) begin
                    taken <= 1'b0;
                    stop <= 1'b0;
                    lbs <= 1'b0;
                    dma_ack <= 1'b0;
                    dma_req <= 1'b0;
                    if (w_sds) begin
                        op <= OP_SEND;
                        dst <= D_WDACK;
                        drq_r <= 1'b1;
                    end else if (w_str) begin
                        op <= OP_TRECV;
                        dst <= D_WACK;
                        drq_r <= 1'b0;
                    end else begin
                        op <= OP_IRECV;
                        dst <= D_WREQ;
                        drq_r <= 1'b0;
                    end
                end else begin
                    unique case (dst)
                    D_IDLE: ;
                    // send: a byte arrives; as an initiator it also
                    // releases the previous byte's ACK (p. 28 T10)
                    D_WDACK: if (byte_end) begin
                        dma_ack <= 1'b0;
                        if (mr_target) begin
                            dcnt <= '0;
                            dst <= D_SETUP;
                        end else
                            dst <= D_WREQ;
                    end
                    D_SETUP: if (!s_ack && tick) begin
                        if (dcnt + CW'(1) >= C_DESKEW) begin
                            dma_req <= 1'b1;
                            dst <= D_WACK;
                        end else
                            dcnt <= dcnt + CW'(1);
                    end
                    // target: ACK answers our REQ (pp. 27, 29)
                    D_WACK: if (op == OP_TRECV && !dma_req) begin
                        // receive: REQ again once ACK and the DMA cycle are over
                        if (!s_ack && !stop)
                            dma_req <= 1'b1;
                    end else if (s_ack) begin
                        dma_req <= 1'b0;
                        if (op == OP_TRECV) begin
                            idr <= s_db;
                            drq_r <= 1'b1;
                            taken <= 1'b0;
                            dst <= D_HOLD;
                        end else begin
                            drq_r <= !stop;
                            taken <= 1'b0;
                            dst <= stop ? D_LAST : D_WDACK;
                        end
                    end
                    D_LAST: if (!s_ack) begin
                        lbs <= 1'b1;
                        dst <= D_IDLE;
                    end
                    // initiator: REQ in the phase TCR names (pp. 28, 30)
                    D_WREQ: if (s_req && phase_match && !(NCR53C80 && stop && op == OP_IRECV)) begin
                        dma_ack <= 1'b1;
                        if (op == OP_IRECV) begin
                            idr <= s_db;
                            drq_r <= !stop;
                            taken <= 1'b0;
                            dst <= D_HOLD;
                        end else
                            dst <= D_WREQOFF;
                    end
                    D_WREQOFF: if (!s_req) begin
                        // the next byte is asked for as REQ goes (p. 28 T9);
                        // after the EOP byte nothing is asked for, and ACK
                        // stays until a further byte or DMA MODE off (p. 24)
                        if (stop)
                            lbs <= 1'b1;
                        else
                            drq_r <= 1'b1;
                        taken <= 1'b0;
                        dst <= D_WDACK;
                    end
                    // receive: the DMA has the byte; release the handshake
                    D_HOLD: if (byte_end) begin
                        if (op == OP_IRECV) begin
                            if (!s_req) begin
                                dma_ack <= 1'b0;
                                dst <= D_WREQ;
                            end
                        end else begin
                            dst <= D_WACK;
                        end
                    end
                    default: dst <= D_IDLE;
                    endcase
                end
            end

            // ---- loss of BSY: the lower six ICR bits and DMA MODE (pp. 13, 16) ----
            if (bsy_hit) begin
                icr_diff <= 1'b0; icr_ack <= 1'b0; icr_bsy <= 1'b0;
                icr_sel <= 1'b0; icr_atn <= 1'b0; icr_dbus <= 1'b0;
                mr[1] <= 1'b0;
                dma_off();
            end else if (w_mr && !(din[1] && s_bsy)) begin
                dma_off();
            end
        end
    end

    // ---- outputs ------------------------------------------------------------

    wire arb_drive = aip && !la;
    wire drv       = !icr_test;    // TEST MODE: every driver off (p. 12)
    wire db_drive  = arb_drive ||
                     (icr_dbus && (mr_target || (!s_io && phase_match)));

    assign db_pull  = (drv && db_drive) ? odr : 8'h00;
    assign dbp_pull = drv && db_drive && ~^odr;
    assign bsy_pull = drv && (icr_bsy || arb_drive);
    assign sel_pull = drv && icr_sel;
    assign atn_pull = drv && icr_atn && !mr_target;
    assign ack_pull = drv && (icr_ack || dma_ack) && !mr_target;
    assign rst_pull = drv && icr_rst;
    assign req_pull = drv && mr_target && (tcr[3] || dma_req);
    assign msg_pull = drv && mr_target && tcr[2];
    assign cd_pull  = drv && mr_target && tcr[1];
    assign io_pull  = drv && mr_target && tcr[0];

    assign drq      = drq_r && !dack;
    assign ready    = mr_block && drq_r;
    assign irq      = irq_r;
    assign dma_dout = idr;

    always_comb begin
        unique case (a)
        3'd0: dout = s_db;
        3'd1: dout = {icr_rst, aip, la, icr_ack, icr_bsy, icr_sel, icr_atn, icr_dbus};
        3'd2: dout = mr;
        3'd3: dout = {NCR53C80 ? lbs : 1'b0, 3'b000, tcr};
        3'd4: dout = {s_rst, s_bsy, s_req, s_msg, s_cd, s_io, s_sel, s_dbp};
        3'd5: dout = {end_dma, drq, par_err, irq_r, phase_match, busy_err, s_atn, s_ack};
        3'd6: dout = idr;
        default: dout = 8'h00;
        endcase
    end
    assign dout_oe = rd_en;

    // DIFF ENBL only drives the 5381s TGS and IGS pins (p. 12)
    wire unused = icr_diff;

endmodule

`default_nettype wire
