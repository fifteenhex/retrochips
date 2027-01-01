// tms9914a_bus.sv - the TMS9914A core behind its real pins: the CPU bus
// (CE, WE, DBIN, RS2..0, ACCRQ/ACCGR, RESET) and the GPIB side as pin
// levels with the direction the transceivers give them.
//
// Source: "TMS9914A General Purpose Interface Bus (GPIB) Controller Data
// Manual" (TI, Dec 1982). Page numbers are the manual's own.
//
// THE HOST CYCLE (Figures 4-2..4-5, p.4-5, 4-6). Everything is sampled
// through two flops, like mc6850_bus, and an access is taken when its
// strobe ENDS, with the values the pins held one clock before:
//
//   read   CE low, DBIN high (Figure 4-2). The data lines are driven
//          while the access lasts; the side effects (an interrupt status
//          register cleared, Data In taken) happen when CE or DBIN ends it.
//   write  CE low, WE low, DBIN low (Figure 4-3). The data is taken at the
//          first of WE and CE to go inactive ("t(su)DA and t(h)DA apply to
//          the first signal to become inactive, whether it is WE or CE").
//   DMA    with ACCGR low the internal CE and the address are disabled
//          and ACCGR addresses Data In (DBIN low, a read, Figure 4-4) or
//          Data Out (DBIN high with WE low, Figure 4-5): "the sense of DBIN
//          is inverted for DMA operation" (p.2-11). A WE pulse during a DMA
//          read is ignored (note 4, Figure 4-4). ACCGR low also clears the
//          ACCRQ request inside the core.
//
// Bits: the manual's D0 is the MSB. `d_in[n]` and `d_out[n]` are the
// pins Dn; the core's bit 7 is D0. `dio_*[n]` is DIO(n+1); the core's
// `dio_out[7]` is DIO8, which is what D0 (the MSB) writes.
//
// RESET is active low (p.2-14: "RESET initializes the TMS9914A at
// power-on") and synchronised; CLK (the phi pin) is sampled and each
// rising edge of the synchronised pin is one core `tick` (the part's own
// clock, 500 kHz to 5 MHz, "need not be synchronous to system clock",
// p.2-14). The core clock must be several times phi.
//
// THE GPIB PINS. Levels: low on the pin is a TRUE line (IEEE-488 is
// negative logic, p.2-11). The part's eight GPIB pins, ATN, DAV, NDAC,
// NRFD, EOI, SRQ and DIO1..8, are push-pull I/O (p.2-13); REN and IFC
// are open drain with an internal pull-up. The manual does not say when
// the part drives a push-pull pin. The pins go through SN75160/161/162
// transceivers whose direction comes from TE and CONT (section 2.4,
// p.2-14), and the part must be receiving where the transceiver drives
// its pin, so the output enables here follow those directions:
//
//   DIO1..8, DAV   driven while TE is high
//   NRFD, NDAC     driven while TE is low (they swap with DAV)
//   ATN            driven while in charge (CONT low)
//   SRQ            driven while not in charge
//   EOI            by TE while ATN is false, by CONT while ATN is true
//   REN, IFC       open drain: pulled low while asserted (no enable)
//
// That is UNVERIFIED as the part's own pin behaviour (doc/tms9914a.md).
// What the core takes as "someone else's" line is the pin level with the
// part's own drive removed, so a pin it holds low is not read back as
// an outside assertion.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module tms9914a_bus (
    input  var logic       clk,         // core clock, not a package pin

    // CPU side
    input  var logic       reset_n,     // RESET, pin 19
    input  var logic       phi,         // clock, pin 18
    input  var logic       ce_n,        // CE, pin 3
    input  var logic       we_n,        // WE, pin 4
    input  var logic       dbin,        // DBIN, pin 5
    input  var logic [2:0] rs,          // RS2..RS0, pins 8, 7, 6
    input  var logic       accgr_n,     // ACCGR, pin 2
    output var logic       accrq_n,     // ACCRQ, pin 1, push-pull
    input  var logic [7:0] d_in,        // D0..D7 (pins 17..10), index = n
    output var logic [7:0] d_out,
    output var logic       d_oe,
    output var logic       int_pull,    // INT, pin 9, open drain, no pull-up
    output var logic       tr,          // TR, pin 39, push-pull

    // transceiver controls
    output var logic       te,          // TE, pin 21
    output var logic       cont_n,      // CONT, pin 30 (low = in charge)

    // GPIB side: pin levels in (low = true), pin value and enable out
    input  var logic [7:0] dio_in,      // DIO1..8, index = n - 1
    output var logic [7:0] dio_o,
    output var logic       dio_oe,
    input  var logic       dav_in,
    output var logic       dav_o,
    output var logic       dav_oe,
    input  var logic       ndac_in,
    output var logic       ndac_o,
    output var logic       ndac_oe,
    input  var logic       nrfd_in,
    output var logic       nrfd_o,
    output var logic       nrfd_oe,
    input  var logic       atn_in,
    output var logic       atn_o,
    output var logic       atn_oe,
    input  var logic       eoi_in,
    output var logic       eoi_o,
    output var logic       eoi_oe,
    input  var logic       srq_in,
    output var logic       srq_o,
    output var logic       srq_oe,
    input  var logic       ren_in,
    output var logic       ren_pull,    // REN, open drain with pull-up
    input  var logic       ifc_in,
    output var logic       ifc_pull     // IFC, open drain with pull-up
);
    // ---- synchronisers ------------------------------------------------------
    // c = {ce_n[16], we_n[15], dbin[14], rs[13:11], accgr_n[10], d[9:2],
    //      reset_n[1], phi[0]}
    logic [16:0] c1, c2, cp;
    // g = {dio[15:8], dav[7], ndac[6], nrfd[5], atn[4], eoi[3], srq[2],
    //      ren[1], ifc[0]}
    logic [15:0] g1, g2;

    always_ff @(posedge clk) begin
        c1 <= {ce_n, we_n, dbin, rs, accgr_n, d_in, reset_n, phi};
        c2 <= c1;
        cp <= c2;
        g1 <= {dio_in, dav_in, ndac_in, nrfd_in, atn_in, eoi_in, srq_in, ren_in, ifc_in};
        g2 <= g1;
    end

    // the access as one sample of the control group presents it
    // (ce_n, we_n, dbin, accgr_n)
    function automatic logic rd_act(input logic ce_n_, input logic dbin_, input logic accgr_n_);
        // CE low and DBIN high, or (ACCGR low and DBIN low: DMA read)
        return (!ce_n_ && dbin_ && accgr_n_) || (!accgr_n_ && !dbin_);
    endfunction
    function automatic logic wr_act(input logic ce_n_, input logic we_n_, input logic dbin_,
                                    input logic accgr_n_);
        // CE, WE and DBIN low, or (ACCGR low, DBIN high, WE low: DMA write)
        return (!ce_n_ && !we_n_ && !dbin_ && accgr_n_) || (!accgr_n_ && dbin_ && !we_n_);
    endfunction
    function automatic logic [2:0] rs_eff(input logic [2:0] rs_, input logic accgr_n_);
        return accgr_n_ ? rs_ : 3'd7;        // ACCGR low addresses Data In / Out
    endfunction

    wire rd_now  = rd_act(c2[16], c2[14], c2[10]);
    wire rd_prev = rd_act(cp[16], cp[14], cp[10]);
    wire wr_now  = wr_act(c2[16], c2[15], c2[14], c2[10]);
    wire wr_prev = wr_act(cp[16], cp[15], cp[14], cp[10]);
    wire rd_fall = rd_prev && !rd_now;
    wire wr_fall = wr_prev && !wr_now;
    wire strobe  = rd_fall || wr_fall;
    wire [2:0] rs_now  = rs_eff(c2[13:11], c2[10]);
    wire [2:0] rs_prev = rs_eff(cp[13:11], cp[10]);

    wire rst  = !c2[1];
    wire tick = c2[0] && !cp[0];

    // the data the host wrote: D0 is the MSB
    wire [7:0] wdata = {cp[2], cp[3], cp[4], cp[5], cp[6], cp[7], cp[8], cp[9]};

    // ---- the GPIB lines as the others hold them -----------------------------
    logic       atn_out, dav_out, ndac_out, nrfd_out, eoi_out, srq_out, ifc_out, ren_out;
    logic [7:0] dio_out;
    logic       cic, te_w, accrq;
    logic [7:0] core_dout;

    // What the others hold is the pin with the part's own assertion taken
    // away. The core ORs its own assertion back in, so a line both hold
    // loses nothing; an enable is not needed (and would make a loop: TE
    // depends on EOI, EOI's enable on TE).
    wire ext_atn  = !g2[4] && !atn_out;
    wire ext_dav  = !g2[7] && !dav_out;
    wire ext_ndac = !g2[6] && !ndac_out;
    wire ext_nrfd = !g2[5] && !nrfd_out;
    wire ext_eoi  = !g2[3] && !eoi_out;
    wire ext_srq  = !g2[2] && !srq_out;
    wire ext_ren  = !g2[1] && !ren_out;
    wire ext_ifc  = !g2[0] && !ifc_out;
    wire [7:0] ext_dio = ~g2[15:8] & ~dio_out;

    tms9914a core (
        .clk, .rst, .tick,
        .cs(strobe), .rd(rd_fall), .wr(wr_fall),
        .rs(strobe ? rs_prev : rs_now),
        .din(wdata), .dout(core_dout), .dout_oe(),
        .int_pull, .tr,
        .dma_gr(!c2[10]), .accrq,
        .atn_out, .dav_out, .ndac_out, .nrfd_out, .eoi_out, .srq_out, .ifc_out, .ren_out,
        .dio_out,
        .ext_atn, .ext_dav, .ext_ndac, .ext_nrfd, .ext_eoi, .ext_srq, .ext_ifc, .ext_ren,
        .ext_dio,
        .cic, .te(te_w)
    );

    // ---- the CPU pins -------------------------------------------------------
    // Driven while a read lasts; the raw pins are ANDed in so the drivers
    // turn off as the strobe ends, not two clocks later (tz, p.4-2).
    // Registers 4 and 5 are not read registers: the lines float.
    wire rd_live = rd_act(ce_n, dbin, accgr_n);
    assign d_oe    = rd_now && rd_live && rs_now != 3'd4 && rs_now != 3'd5;
    assign accrq_n = !accrq;
    for (genvar n = 0; n < 8; n++) begin : g_d
        assign d_out[n] = core_dout[7 - n];          // D0 is the MSB
    end

    // ---- the transceiver controls and the GPIB pins --------------------------
    assign te     = te_w;
    assign cont_n = !cic;

    wire atn_line = atn_out || ext_atn;
    assign dio_o   = ~dio_out;
    assign dio_oe  = te_w;
    assign dav_o   = !dav_out;
    assign dav_oe  = te_w;
    assign ndac_o  = !ndac_out;
    assign ndac_oe = !te_w;
    assign nrfd_o  = !nrfd_out;
    assign nrfd_oe = !te_w;
    assign atn_o   = !atn_out;
    assign atn_oe  = cic;
    assign eoi_o   = !eoi_out;
    assign eoi_oe  = atn_line ? cic : te_w;
    assign srq_o   = !srq_out;
    assign srq_oe  = !cic;
    assign ren_pull = ren_out;
    assign ifc_pull = ifc_out;

    wire _unused = &{1'b0, c2[15], c2[9:2], cp[1]};
endmodule

`default_nettype wire
