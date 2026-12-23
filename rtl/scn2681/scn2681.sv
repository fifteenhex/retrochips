// scn2681.sv - Signetics SCN2681 dual asynchronous receiver/transmitter
// (DUART), functional core.
//
// Source: the SCN2681 product specification (February 20, 1985) in
// Signetics' 1986 Microprocessor data manual, pp. 2-189..2-207. "p."
// below is the book's page; doc/scn2681.md has every register bit with its
// page, and keeps what is unverified apart from what is not built.
//
// ONE CLOCK, ONE ENABLE. Nothing is clocked by X1/CLK: its rate arrives as
// `x1_en`, one `clk` per X1 period, so the core runs at any FPGA clock
// faster than X1 (3.6864 MHz on every board the data sheet has in mind).
// The external clock inputs (IP2..IP6 as TxC/RxC/CTCLK) are edge-detected
// on `clk`, so `clk` must also be at least twice the fastest of them.
//
// THE BUS is the register interface with the chip enable already decoded:
// `cs` (CEN low), `rw` (1 = read: RDN low; 0 = write: WRN low), `addr`
// (A3..A0) and `din`. `dout` is combinational from `addr`, so a host reads
// it during the access; `stb` is one clk on which the access completes, and
// every side effect lands on it: a write's register load ("the transfer
// occurs on the rising edge" of WRN, p. 2-190), and a read's pop of the
// receive FIFO, clearing of the IPCR, step of the MR pointer, or start/stop
// of the counter. The real CEN/RDN/WRN cycle is scn2681_bus.sv.
//
// `rst` is the RESET pin (active HIGH on this part, p. 2-190), taken
// synchronously.
//
// OUTPUTS. OP7..OP0 are the complement of the output port register unless
// OPCR/MR select another function, and some of those make the pin open
// drain (p. 2-191, p. 2-200): `op` is the level the part drives or, where
// `op_od` is set, 1 = released and 0 = pulling low. INTRN is open drain:
// `intr_pull` = 1 is pulling it low.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module scn2681 #(
    // 1: RxDA, RxDB and IP6..IP0 go through two synchronising flops here.
    // 0: the host has synchronised them already (the bus layer does, so
    // the pins stay aligned with the strobes; a C host needs none).
    parameter bit SYNC_INPUTS = 1
) (
    input  var logic       clk,
    input  var logic       rst,      // RESET pin, active high, synchronous
    input  var logic       x1_en,    // one clk per X1/CLK period

    // processor bus, CEN decoded
    input  var logic       cs,
    input  var logic       rw,       // 1 = read
    input  var logic [3:0] addr,     // A3..A0
    input  var logic [7:0] din,
    input  var logic       stb,      // one clk: the access completes
    output var logic [7:0] dout,
    output var logic       dout_oe,  // this chip is answering a read

    // serial and port pins, levels as on the package
    input  var logic       rxda,
    input  var logic       rxdb,
    output var logic       txda,
    output var logic       txdb,
    input  var logic [6:0] ip,       // IP6..IP0
    output var logic [7:0] op,       // OP7..OP0
    output var logic [7:0] op_od,    // 1 = that OP pin is open drain now
    output var logic       intr_pull // INTRN, open drain: 1 = pulling low
);
    // ---- inputs ----------------------------------------------------------

    logic rxa_s, rxb_s;
    logic [6:0] ip_s;
    if (SYNC_INPUTS) begin : g_sync
        rc_sync u_rxa (.clk, .rst, .tick(1'b1), .pin(rxda),
                       .level(), .now(rxa_s), .rise(), .fall());
        rc_sync u_rxb (.clk, .rst, .tick(1'b1), .pin(rxdb),
                       .level(), .now(rxb_s), .rise(), .fall());
        for (genvar i = 0; i < 7; i++) begin : g_ip
            rc_sync u_ip (.clk, .rst, .tick(1'b1), .pin(ip[i]),
                          .level(), .now(ip_s[i]), .rise(), .fall());
        end
    end else begin : g_nosync
        assign rxa_s = rxda;
        assign rxb_s = rxdb;
        assign ip_s  = ip;
    end

    // edges of the clock inputs, on clk; the register follows the pin
    // through reset so that reset makes no edge
    logic [6:0] ip_q;
    always_ff @(posedge clk)
        ip_q <= ip_s;
    wire [6:0] ip_rise = ip_s & ~ip_q & {7{!rst}};
    wire [6:0] ip_fall = ~ip_s & ip_q & {7{!rst}};

    // ---- access decode (Table 1, p. 2-195) --------------------------------

    wire rd = stb && cs && rw;
    wire wr = stb && cs && !rw;
    wire [15:0] rsel = rd ? 16'd1 << addr : 16'd0;
    wire [15:0] wsel = wr ? 16'd1 << addr : 16'd0;

    // ---- shared registers --------------------------------------------------

    logic [7:0] csra, csrb, acr, imr, ctur, ctlr, opcr, opr;

    always_ff @(posedge clk) begin
        if (rst) begin
            // RESET clears SRA, SRB, IMR, ISR, OPR and OPCR (p. 2-190). The
            // rest are cleared too, the C/T put in timer mode (p. 2-201);
            // doc: unverified
            csra <= 8'h00;
            csrb <= 8'h00;
            acr  <= 8'h60;
            imr  <= 8'h00;
            ctur <= 8'h00;
            ctlr <= 8'h00;
            opcr <= 8'h00;
            opr  <= 8'h00;
        end else begin
            if (wsel[1])  csra <= din;
            if (wsel[4])  acr  <= din;
            if (wsel[5])  imr  <= din;
            if (wsel[6])  ctur <= din;
            if (wsel[7])  ctlr <= din;
            if (wsel[9])  csrb <= din;
            if (wsel[13]) opcr <= din;
            // set/reset output port bits (p. 2-193); the transmitters'
            // automatic RTS reset clears OPR[0]/OPR[1] (MR2[5], p. 2-198)
            opr <= (opr | (wsel[14] ? din : 8'h00)) & ~(wsel[15] ? din : 8'h00)
                   & ~{6'b0, rts_offb, rts_offa};
        end
    end

    // ---- counter/timer -----------------------------------------------------

    logic [15:0] ct_count;
    logic        ct_out, ct_rdy, ct_q;
    logic        txa_bit, txb_bit;

    scn2681_ct u_ct (
        .clk, .rst, .x1_en, .mode(acr[6:4]), .preload({ctur, ctlr}),
        .ip2_en(ip_rise[2]), .txa_en(txa_bit), .txb_en(txb_bit),
        .start(rsel[14]), .stop(rsel[15]),
        .count(ct_count), .out(ct_out), .rdy(ct_rdy)
    );

    always_ff @(posedge clk)
        ct_q <= rst ? 1'b1 : ct_out;
    wire ct_rise = ct_out && !ct_q;

    // ---- clock selectors (p. 2-198) ----------------------------------------
    //
    // External clocks: the receiver samples on the RISING edge of RxC, the
    // transmitter shifts on the FALLING edge of TxC (p. 2-191).

    logic rxa_t, rxa_1x, rxa_l, txa_t, txa_1x, txa_l;
    logic rxb_t, rxb_1x, rxb_l, txb_t, txb_1x, txb_l;

    scn2681_clksel u_rxa (.clk, .rst, .x1_en, .code(csra[7:4]), .acr7(acr[7]),
        .ext_en(ip_rise[4]), .ext_lvl(ip_s[4]), .ct_en(ct_rise), .ct_lvl(ct_out),
        .tick(rxa_t), .is1x(rxa_1x), .lvl(rxa_l));
    scn2681_clksel u_txa (.clk, .rst, .x1_en, .code(csra[3:0]), .acr7(acr[7]),
        .ext_en(ip_fall[3]), .ext_lvl(ip_s[3]), .ct_en(ct_rise), .ct_lvl(ct_out),
        .tick(txa_t), .is1x(txa_1x), .lvl(txa_l));
    scn2681_clksel u_rxb (.clk, .rst, .x1_en, .code(csrb[7:4]), .acr7(acr[7]),
        .ext_en(ip_rise[6]), .ext_lvl(ip_s[6]), .ct_en(ct_rise), .ct_lvl(ct_out),
        .tick(rxb_t), .is1x(rxb_1x), .lvl(rxb_l));
    scn2681_clksel u_txb (.clk, .rst, .x1_en, .code(csrb[3:0]), .acr7(acr[7]),
        .ext_en(ip_fall[5]), .ext_lvl(ip_s[5]), .ct_en(ct_rise), .ct_lvl(ct_out),
        .tick(txb_t), .is1x(txb_1x), .lvl(txb_l));

    // ---- channels ----------------------------------------------------------

    logic [7:0] mra, sra, rhra, mrb, srb, rhrb;
    logic       isr_rxa, txrdya, dbrka, rts_holda, rts_offa;
    logic       isr_rxb, txrdyb, dbrkb, rts_holdb, rts_offb;
    logic       txa1x_l, rxa1x_l, txb1x_l, rxb1x_l;

    scn2681_chan u_cha (
        .clk, .rst, .wr_mr(wsel[0]), .rd_mr(rsel[0]), .wr_cr(wsel[2]),
        .wr_thr(wsel[3]), .rd_rhr(rsel[3]), .din,
        .mr_q(mra), .sr(sra), .rhr(rhra),
        .rx_tick(rxa_t), .rx_1x(rxa_1x), .tx_tick(txa_t), .tx_1x(txa_1x),
        .rxd(rxa_s), .cts_n(ip_s[0]), .txd(txda), .tx_bit(txa_bit),
        .tx1x_lvl(txa1x_l), .rx1x_lvl(rxa1x_l),
        .isr_rx(isr_rxa), .txrdy(txrdya), .dbrk(dbrka),
        .rts_hold(rts_holda), .rts_off(rts_offa)
    );
    scn2681_chan u_chb (
        .clk, .rst, .wr_mr(wsel[8]), .rd_mr(rsel[8]), .wr_cr(wsel[10]),
        .wr_thr(wsel[11]), .rd_rhr(rsel[11]), .din,
        .mr_q(mrb), .sr(srb), .rhr(rhrb),
        .rx_tick(rxb_t), .rx_1x(rxb_1x), .tx_tick(txb_t), .tx_1x(txb_1x),
        .rxd(rxb_s), .cts_n(ip_s[1]), .txd(txdb), .tx_bit(txb_bit),
        .tx1x_lvl(txb1x_l), .rx1x_lvl(rxb1x_l),
        .isr_rx(isr_rxb), .txrdy(txrdyb), .dbrk(dbrkb),
        .rts_hold(rts_holdb), .rts_off(rts_offb)
    );

    // ---- input port change detectors (p. 2-193, p. 2-200) ------------------
    //
    // IP3..IP0 are sampled at 38.4 kHz (X1 / 96); a change is two
    // successive samples at the new level. Reading the IPCR clears the
    // change bits.

    logic [6:0] smp_div;
    logic [3:0] ip_last, ip_acc, delta;
    wire        smp = x1_en && smp_div == 7'd95;

    always_ff @(posedge clk) begin
        if (rst) begin
            smp_div <= 7'd0;
            ip_last <= ip_s[3:0];
            ip_acc  <= ip_s[3:0];
            delta   <= 4'b0000;
        end else begin
            if (x1_en)
                smp_div <= smp ? 7'd0 : smp_div + 7'd1;
            if (rsel[4])
                delta <= 4'b0000;
            if (smp) begin
                ip_last <= ip_s[3:0];
                for (int i = 0; i < 4; i++)
                    if (ip_s[i] == ip_last[i] && ip_s[i] != ip_acc[i]) begin
                        ip_acc[i] <= ip_s[i];
                        delta[i]  <= 1'b1;
                    end
            end
        end
    end

    // ---- interrupts (p. 2-200, p. 2-201) -----------------------------------

    wire       ipc = |(delta & acr[3:0]);
    wire [7:0] isr = {ipc, dbrkb, isr_rxb, txrdyb, ct_rdy, dbrka, isr_rxa, txrdya};
    assign intr_pull = |(isr & imr);

    // ---- read data (Table 1, p. 2-195) -------------------------------------

    always_comb begin
        unique case (addr)
            4'h0: dout = mra;
            4'h1: dout = sra;
            4'h3: dout = rhra;
            4'h4: dout = {delta, ip_s[3:0]};
            4'h5: dout = isr;
            4'h6: dout = ct_count[15:8];
            4'h7: dout = ct_count[7:0];
            4'h8: dout = mrb;
            4'h9: dout = srb;
            4'hb: dout = rhrb;
            4'hd: dout = {1'b1, ip_s};
            default: dout = 8'h00;   // reserved, start and stop: doc, unverified
        endcase
    end
    assign dout_oe = cs && rw;

    // ---- output port (p. 2-193, p. 2-195, p. 2-199, p. 2-200) --------------

    logic op3, op2;
    always_comb begin
        unique case (opcr[3:2])
            2'b00: op3 = !opr[3];
            2'b01: op3 = ct_out;
            2'b10: op3 = txb_1x ? txb_l : txb1x_l;
            default: op3 = rxb_1x ? rxb_l : rxb1x_l;
        endcase
        unique case (opcr[1:0])
            2'b00: op2 = !opr[2];
            2'b01: op2 = txa_l;
            2'b10: op2 = txa_1x ? txa_l : txa1x_l;
            default: op2 = rxa_1x ? rxa_l : rxa1x_l;
        endcase
    end

    assign op = {
        opcr[7] ? !txrdyb : !opr[7],
        opcr[6] ? !txrdya : !opr[6],
        opcr[5] ? !isr_rxb : !opr[5],
        opcr[4] ? !isr_rxa : !opr[4],
        op3, op2,
        !(opr[1] && !rts_holdb),
        !(opr[0] && !rts_holda)
    };
    assign op_od = {opcr[7], opcr[6], opcr[5], opcr[4], opcr[3:2] == 2'b01, 3'b000};

    // the edges and strobes not every function uses (A1 reads are pure)
    wire unused = &{1'b0, wsel[12], rsel[1], rsel[2], rsel[5], rsel[6], rsel[7], rsel[9],
                    rsel[10], rsel[12], rsel[13], ip_rise[5], ip_rise[3], ip_rise[1:0],
                    ip_fall[6], ip_fall[4], ip_fall[2:0]};
endmodule

`default_nettype wire
