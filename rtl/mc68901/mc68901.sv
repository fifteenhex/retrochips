// mc68901.sv - Motorola MC68901 Multi-Function Peripheral, functional core.
//
// Sources: Motorola data sheet ADI-984 "MC68901 Multi-Function Peripheral"
// (Advance Information, January 1984) and the MC68901 Technical Summary in
// the M68000 Family Reference (1988), pp. 8-40..8-66, which corrects the
// former in four places (doc/mc68901.md, "Where the documents differ").
// Section and page numbers below are the data sheet's unless marked TS.
//
// ONE CLOCK. The timer clock XTAL is the enable `xtal_en` (one `clk` per
// XTAL cycle). The USART's clocks TC and RC and every other pin are
// levels sampled on `clk` through rc_sync, so the core runs at any FPGA
// clock a few times faster than the fastest of them (XTAL is 4 MHz at
// most, 7.6 Table 7.6).
//
// BUS. The asynchronous /CS /DS R/W /DTACK cycle and the /IACK cycle are
// mc68901_bus.sv. Here the bus is a port: `cs` says the chip is accessed
// at `addr` (RS5..RS1) with `rw`, as a level for the whole data phase,
// and `acc` (one clk, with `cs`) is the instant the access completes --
// the trailing edge of /DS or /CS, where a write is latched ("latches
// data on the rising edge for writes", 2.1.3.2) and a read's side
// effects happen. `dout` is combinational from `addr`, so a host can look
// with no side effects. `ds_rise` (one clk) is the rising edge of the /DS
// PIN whether or not the chip is selected: the timer data registers read
// back the counter "captured on the last low-to-high transition of the DS
// pin" (5.2.1).
//
// INTERRUPTS (section 3). Sixteen channels, A = 15..8, B = 7..0 (Figure
// 3-4; Table 3-1 gives the priority, 15 highest):
//   15 I7   14 I6   13 timer A   12 receive buffer full   11 receive error
//   10 transmit buffer empty   9 transmit error   8 timer B
//    7 I5    6 I4 (TAI in pulse-width mode)   5 timer C   4 timer D
//    3 I3 (TBI in pulse-width mode)   2 I2   1 I1   0 I0
// An event on an ENABLED channel sets its pending bit (IER = 0 also clears
// it); a pending bit with its MASK bit set requests service, unless a
// channel of the same or higher priority is IN SERVICE (3.4.3). `iack`
// (one clk) passes the vector of the highest such channel: {VR[7:4],
// channel} (Figure 3-1); it clears that pending bit and, with VR's S bit
// set (software end of interrupt), sets its in-service bit (3.4.3 and
// TS p. 8-49; the 1984 Figure 3-4(c) has the S bit's sense reversed). With
// S clear the in-service bits are held at zero (Figure 3-2).
//
// GPIP EDGES (4.2.2). "The transition detector is an exclusive-OR gate
// whose inputs are the edge bit and the input buffer", so writing AER can
// itself make an interrupt, as the data sheet warns, and so can putting a
// timer into or out of pulse-width mode (5.1.2). Pulse-width mode selects
// TAI/TBI for channels 6/3 and turns their active edge round (5.1.2; TS
// Figure 7, which shows event-count mode does NOT take the channel -- the
// 1984 text says it does; doc/mc68901.md). The input buffer of a line
// programmed as an output is the line itself, which carries the output
// (UNVERIFIED that an output line interrupts on its own transitions).
//
// RESETS. `por` is power-on (not a pin): every register defined, which
// the real part does not promise. `res` is the RESET pin, held: "all
// internal MFP registers are cleared except for the timer data registers
// ..., the USART data register (UDR), the transmitter status register
// (TSR)" (2.2.3; TS p. 8-46); timers stop, their outputs go low, the
// receiver and transmitter are disabled, every GPIP line is an input. VR
// is cleared (TS: "the vector register (VR) is initialized to a $00"; the
// 1984 text says $0F, doc/mc68901.md).
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module mc68901 (
    input  var logic       clk,
    input  var logic       por,       // power-on, synchronous, active high
    input  var logic       res,       // RESET pin asserted, synchronised
    input  var logic       xtal_en,   // one clk per XTAL cycle

    // processor bus (mc68901_bus.sv has the real cycle)
    input  var logic       cs,        // being accessed at addr (level)
    input  var logic       acc,       // the access completes now (one clk)
    input  var logic       rw,        // 1 = read
    input  var logic [4:0] addr,      // RS5..RS1
    input  var logic [7:0] din,
    output var logic [7:0] dout,
    output var logic       dout_oe,   // this chip is driving D7..D0
    input  var logic       ds_rise,   // rising edge of the /DS pin (one clk)

    // interrupt acknowledge
    input  var logic       iack,      // pass the vector now (one clk)
    output var logic [7:0] vec,
    output var logic       irq,       // 1 = /IRQ asserted (open drain)

    // general purpose I/O
    input  var logic [7:0] gpip_in,   // pin levels
    output var logic [7:0] gpip_out,
    output var logic [7:0] gpip_oe,   // = DDR

    // timers
    input  var logic       tai,
    input  var logic       tbi,
    output var logic       tao,
    output var logic       tbo,
    output var logic       tco,
    output var logic       tdo,

    // USART
    input  var logic       si,
    output var logic       so,
    output var logic       so_oe,
    input  var logic       rc,
    input  var logic       tc,
    output var logic       rr_n,
    output var logic       tr_n
);
    wire rst = por || res;

    // ---- register decode (Table 1-1) -----------------------------------
    localparam logic [4:0] A_GPIP = 5'h00, A_AER = 5'h01, A_DDR = 5'h02,
        A_IERA = 5'h03, A_IERB = 5'h04, A_IPRA = 5'h05, A_IPRB = 5'h06,
        A_ISRA = 5'h07, A_ISRB = 5'h08, A_IMRA = 5'h09, A_IMRB = 5'h0A,
        A_VR = 5'h0B, A_TACR = 5'h0C, A_TBCR = 5'h0D, A_TCDCR = 5'h0E,
        A_TADR = 5'h0F, A_TBDR = 5'h10, A_TCDR = 5'h11, A_TDDR = 5'h12,
        A_SCR = 5'h13, A_UCR = 5'h14, A_RSR = 5'h15, A_TSR = 5'h16,
        A_UDR = 5'h17;

    wire wr = cs && acc && !rw;
    wire rd = cs && acc && rw;
    function automatic logic w(input logic [4:0] a);
        w = wr && addr == a;
    endfunction

    // ---- pins ----------------------------------------------------------
    logic [7:0] gp_s;
    logic       tai_lv, tbi_lv, tai_r, tai_f, tbi_r, tbi_f;
    logic       si_s, rc_r, tc_r, tc_f;
    for (genvar i = 0; i < 8; i++) begin : g_gp
        rc_sync u_gp (.clk, .rst, .tick(1'b1), .pin(gpip_in[i]),
                      .level(), .now(gp_s[i]), .rise(), .fall());
    end
    // the timer inputs are sampled at the timer clock: "the input signal
    // may only transition once every four timer clock periods" (5.1.3)
    rc_sync u_tai (.clk, .rst, .tick(xtal_en), .pin(tai),
                   .level(tai_lv), .now(), .rise(tai_r), .fall(tai_f));
    rc_sync u_tbi (.clk, .rst, .tick(xtal_en), .pin(tbi),
                   .level(tbi_lv), .now(), .rise(tbi_r), .fall(tbi_f));
    rc_sync u_si  (.clk, .rst, .tick(1'b1), .pin(si),
                   .level(), .now(si_s), .rise(), .fall());
    rc_sync u_rc  (.clk, .rst, .tick(1'b1), .pin(rc),
                   .level(), .now(), .rise(rc_r), .fall());
    rc_sync u_tc  (.clk, .rst, .tick(1'b1), .pin(tc),
                   .level(), .now(), .rise(tc_r), .fall(tc_f));

    // ---- GPIP (section 4) ----------------------------------------------
    logic [7:0] gpdr, aer, ddr;
    always_ff @(posedge clk) begin
        if (rst) begin
            gpdr <= 8'd0; aer <= 8'd0; ddr <= 8'd0;
        end else begin
            if (w(A_GPIP)) gpdr <= din;
            if (w(A_AER))  aer  <= din;
            if (w(A_DDR))  ddr  <= din;
        end
    end
    assign gpip_out = gpdr;
    assign gpip_oe  = ddr;
    // "data will be passed directly from the bits of the data register
    // for pins which are defined as outputs" (4.2.1)
    wire [7:0] gpip_rd = (gpdr & ddr) | (gp_s & ~ddr);

    // ---- timers (section 5) --------------------------------------------
    logic [3:0] acr, bcr;
    logic [2:0] ccr, dcr;
    always_ff @(posedge clk) begin
        if (rst) begin
            acr <= 4'd0; bcr <= 4'd0; ccr <= 3'd0; dcr <= 3'd0;
        end else begin
            if (w(A_TACR)) acr <= din[3:0];
            if (w(A_TBCR)) bcr <= din[3:0];
            if (w(A_TCDCR)) begin
                ccr <= din[6:4];
                dcr <= din[2:0];
            end
        end
    end
    wire a_pw = acr[3] && acr[2:0] != 3'd0;
    wire b_pw = bcr[3] && bcr[2:0] != 3'd0;

    // The auxiliary input's active level and edge are AER bit 4 (TAI) and
    // bit 3 (TBI): 1 = high / rising (5.1.2, 5.1.3).
    wire a_act  = aer[4] ? tai_lv : !tai_lv;
    wire b_act  = aer[3] ? tbi_lv : !tbi_lv;
    wire a_edge = aer[4] ? tai_r : tai_f;
    wire b_edge = aer[3] ? tbi_r : tbi_f;

    logic [7:0] cnt_a, cnt_b, cnt_c, cnt_d;
    logic       to_a, to_b, to_c, to_d;
    mc68901_timer u_tma (.clk, .por, .rst, .xtal_en, .mode(acr),
        .aux_act(a_act), .aux_edge(a_edge), .wr_data(w(A_TADR)), .din,
        .out_clr(w(A_TACR) && din[4]), .count(cnt_a), .timeout(to_a), .out(tao));
    mc68901_timer u_tmb (.clk, .por, .rst, .xtal_en, .mode(bcr),
        .aux_act(b_act), .aux_edge(b_edge), .wr_data(w(A_TBDR)), .din,
        .out_clr(w(A_TBCR) && din[4]), .count(cnt_b), .timeout(to_b), .out(tbo));
    mc68901_timer u_tmc (.clk, .por, .rst, .xtal_en, .mode({1'b0, ccr}),
        .aux_act(1'b0), .aux_edge(1'b0), .wr_data(w(A_TCDR)), .din,
        .out_clr(1'b0), .count(cnt_c), .timeout(to_c), .out(tco));
    mc68901_timer u_tmd (.clk, .por, .rst, .xtal_en, .mode({1'b0, dcr}),
        .aux_act(1'b0), .aux_edge(1'b0), .wr_data(w(A_TDDR)), .din,
        .out_clr(1'b0), .count(cnt_d), .timeout(to_d), .out(tdo));

    // what a read of a timer data register returns: the counter as it
    // stood at the last rising edge of /DS (5.2.1)
    logic [7:0] cap_a, cap_b, cap_c, cap_d;
    always_ff @(posedge clk) begin
        if (por) begin
            cap_a <= 8'd0; cap_b <= 8'd0; cap_c <= 8'd0; cap_d <= 8'd0;
        end else if (ds_rise) begin
            cap_a <= cnt_a; cap_b <= cnt_b; cap_c <= cnt_c; cap_d <= cnt_d;
        end
    end

    // ---- interrupt controller (section 3) ------------------------------
    logic [15:0] ier, ipr, isr, imr;
    logic [7:4]  vr;
    logic        s_bit;

    // the edge detectors: a pin channel sees its line, or TAI/TBI in
    // pulse-width mode with the edge bit turned round
    logic [7:0] src, edg;
    always_comb begin
        src = gpip_rd;
        edg = aer;
        if (a_pw) begin src[4] = tai_lv; edg[4] = !aer[4]; end
        if (b_pw) begin src[3] = tbi_lv; edg[3] = !aer[3]; end
    end
    // the detector's output rises on an active transition: with the edge
    // bit at 1 it is the line, at 0 the line inverted
    wire [7:0] det = ~(src ^ edg);
    logic [7:0] det_p;
    always_ff @(posedge clk)
        det_p <= det;
    wire [7:0] gp_ev = det & ~det_p & {8{!rst}};

    logic ev_rxf, ev_rxe, ev_txe, ev_txr;
    wire [15:0] ev = {gp_ev[7], gp_ev[6], to_a, ev_rxf, ev_rxe, ev_txe, ev_txr, to_b,
                      gp_ev[5], gp_ev[4], to_c, to_d, gp_ev[3:0]};

    // service requests: pending, unmasked, and above every channel in
    // service
    wire [15:0] req = ipr & imr;
    logic [15:0] above;
    always_comb begin
        logic blk;
        blk = 1'b0;
        for (int c = 15; c >= 0; c--) begin
            blk = blk || isr[c];
            above[c] = !blk;
        end
    end
    wire [15:0] elig = req & above;
    logic [3:0] ch;
    always_comb begin
        ch = 4'd0;
        for (int c = 0; c < 16; c++)
            if (elig[c]) ch = c[3:0];
    end
    assign irq = |elig;
    assign vec = {vr, ch};

    wire [15:0] ier_n = {w(A_IERA) ? din : ier[15:8], w(A_IERB) ? din : ier[7:0]};
    wire [15:0] ack   = (iack && irq) ? (16'd1 << ch) : 16'd0;

    always_ff @(posedge clk) begin
        if (rst) begin
            ier <= 16'd0; ipr <= 16'd0; isr <= 16'd0; imr <= 16'd0;
            vr <= 4'd0; s_bit <= 1'b0;
        end else begin
            ier <= ier_n;
            // "A single bit of the interrupt pending registers is cleared
            // in software by writing ones to all bit positions except the
            // bit to be cleared" (3.3.2); an event in the same clock wins
            ipr <= ((ipr & {w(A_IPRA) ? din : 8'hFF, w(A_IPRB) ? din : 8'hFF} & ~ack)
                    | (ev & ier)) & ier_n;
            if (w(A_IMRA)) imr[15:8] <= din;
            if (w(A_IMRB)) imr[7:0]  <= din;
            if (w(A_VR)) begin
                vr    <= din[7:4];
                s_bit <= din[3];
            end
            if (!(w(A_VR) ? din[3] : s_bit))
                isr <= 16'd0;
            else
                isr <= (isr & {w(A_ISRA) ? din : 8'hFF, w(A_ISRB) ? din : 8'hFF})
                       | ack;
        end
    end

    // ---- USART (section 6) ---------------------------------------------
    logic [7:0] scr, ucr, rsr, tsr, rbuf;
    mc68901_usart u_usart (
        .clk, .por, .rst,
        .tc_rise(tc_r), .tc_fall(tc_f), .rc_rise(rc_r), .si(si_s),
        .din,
        .wr_scr(w(A_SCR)), .wr_ucr(w(A_UCR)), .wr_rsr(w(A_RSR)),
        .wr_tsr(w(A_TSR)), .wr_udr(w(A_UDR)),
        .rd_rsr(rd && addr == A_RSR), .rd_tsr(rd && addr == A_TSR),
        .rd_udr(rd && addr == A_UDR),
        .err_en(ier[11]),
        .scr, .ucr, .rsr, .tsr, .rbuf,
        .so, .so_oe, .rr_n, .tr_n,
        .ev_rx_full(ev_rxf), .ev_rx_err(ev_rxe),
        .ev_tx_empty(ev_txe), .ev_tx_err(ev_txr)
    );

    // ---- read mux --------------------------------------------------------
    always_comb begin
        case (addr)
            A_GPIP:  dout = gpip_rd;
            A_AER:   dout = aer;
            A_DDR:   dout = ddr;
            A_IERA:  dout = ier[15:8];
            A_IERB:  dout = ier[7:0];
            A_IPRA:  dout = ipr[15:8];
            A_IPRB:  dout = ipr[7:0];
            A_ISRA:  dout = isr[15:8];
            A_ISRB:  dout = isr[7:0];
            A_IMRA:  dout = imr[15:8];
            A_IMRB:  dout = imr[7:0];
            A_VR:    dout = {vr, s_bit, 3'b000};     // "unused bits are read as zero"
            A_TACR:  dout = {4'b0000, acr};          // bits 7..5 read as zero; the
            A_TBCR:  dout = {4'b0000, bcr};          // reset bit 4 is not stored
            A_TCDCR: dout = {1'b0, ccr, 1'b0, dcr};
            A_TADR:  dout = cap_a;
            A_TBDR:  dout = cap_b;
            A_TCDR:  dout = cap_c;
            A_TDDR:  dout = cap_d;
            A_SCR:   dout = scr;
            A_UCR:   dout = ucr;
            A_RSR:   dout = rsr;
            A_TSR:   dout = tsr;
            A_UDR:   dout = rbuf;
            default: dout = 8'h00;                   // RS = 18..1F: no register
        endcase
    end
    assign dout_oe = cs && rw;
endmodule

`default_nettype wire
