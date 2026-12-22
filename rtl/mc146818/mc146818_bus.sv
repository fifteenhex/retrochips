// mc146818_bus.sv - the MC146818 core behind its multiplexed bus and MOTEL.
//
// The bus (data sheet ADI-856-R1, pp. 3-706..3-708, Figures 2-4 and 9):
//
//   AS    "The falling edge of AS or ALE causes the address to be latched";
//         AD0..AD5 are latched, AD6 and AD7 are not part of the address.
//   MOTEL "The MC146818 automatically selects the processor type by using
//         AS/ALE to latch the state of the DS/RD pin": DS LOW at the fall
//         of AS is a Motorola bus (DS, R/W), DS HIGH is an Intel bus
//         (/RD on DS, /WR on R/W).
//   Motorola: DS is a positive pulse; R/W high is a read. The chip drives
//         AD7..0 while DS is high on a read, and "the trailing edge of DS
//         causes the Real-Time Clock plus RAM to latch the written data".
//   Intel: /RD low makes the chip drive the bus (it "ceases driving the
//         bus ... when RD rises"); /WR is "the write (W) pulse on many
//         generic RAMs", so the data are taken at its trailing (rising)
//         edge.
//   /CE   "not latched and must be stable during DS and AS"; "Bus cycles
//         which take place without asserting CE cause no actions"; "When
//         CE is high, the multiplexed bus output is in a high-impedance
//         state". The address and MOTEL latches therefore follow the
//         bus only while /CE is low (UNVERIFIED: the data sheet says the
//         inputs are "disconnected" with /CE high, and its tCS is a
//         set-up of /CE before AS falls).
//
// Every bus pin goes through the same two synchronising flops, so they
// stay aligned with each other, and each edge is acted on with the values
// sampled on the clock BEFORE it -- the address while AS was still high,
// the write data while DS (or /WR) was still asserted. The data sheet's
// hold times after those edges are 0..20 ns (5 V column), which only
// this alignment respects. The core clock must be several times faster
// than the bus strobes; the 5 V part's shortest pulse is PWEH = 325 ns.
//
// A read's side effects happen at its trailing edge; while it is in
// progress the core holds register C stable (its double latch).
//
// OSC1 is synchronised the same way and its rising edge is the core's
// time-base enable, so OSC1 must also be slower than half the core clock.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module mc146818_bus (
    input  var logic       clk,
    input  var logic       por,      // power-on reset (not a pin)
    input  var logic       osc1,     // OSC1 time base
    input  var logic       reset_n,  // RESET pin
    input  var logic       ps,       // PS pin
    input  var logic       ckfs,     // CKFS pin (strapped)
    input  var logic       as,       // AS / ALE
    input  var logic       ds,       // DS / E / PHI2, or /RD
    input  var logic       rw,       // R/W, or /WR
    input  var logic       ce_n,
    input  var logic [7:0] ad_in,
    output var logic [7:0] ad_out,
    output var logic       ad_oe,
    output var logic       irq_pull, // 1 = pulling /IRQ low
    output var logic       sqw,
    output var logic       ckout
);
    // {as, ds, rw, ce_n, ad}: 1+1+1+1+8 = 12 bits
    logic [11:0] m1, m2;
    logic [8:0]  prev;     // {ce_n, ad} one clock older
    logic [2:0]  osc_s;
    logic [1:0]  res_s, ps_s;
    always_ff @(posedge clk) begin
        m1    <= {as, ds, rw, ce_n, ad_in};
        m2    <= m1;
        prev  <= m2[8:0];
        osc_s <= {osc_s[1:0], osc1};
        res_s <= {res_s[0], reset_n};
        ps_s  <= {ps_s[0], ps};
    end
    wire       as_s = m2[11], ds_s = m2[10], rw_s = m2[9], ce_s = m2[8];
    wire [5:0] ad_s = m2[5:0];   // AD6 and AD7 are not address
    wire       ce_p = prev[8];
    wire [7:0] ad_p = prev[7:0];

    // Address latch and MOTEL: D latches, transparent while AS is high
    // (Figure 9 draws MOTEL as one), closed by its fall. The register
    // below follows the synchronised bus while AS is high, so at the fall
    // it holds the value from the clock before -- what was on the pins
    // while AS was still high.
    logic [5:0] a_lat;
    logic       mot;      // 1 = Motorola (DS low during AS)
    always_ff @(posedge clk) begin
        if (por) begin
            a_lat <= '0; mot <= 1'b1;
        end else if (as_s && !ce_s) begin
            a_lat <= ad_s;
            mot   <= !ds_s;
        end
    end
    // the latch output, transparent while AS is high
    wire mot_now = (as_s && !ce_s) ? !ds_s : mot;

    // Data phase. Motorola: DS high, R/W says which. Intel: /RD low or
    // /WR low. While AS is high neither bus has a data phase (DS is low
    // on the one, /RD high on the other).
    wire rd_now = mot_now ? (ds_s && rw_s)  : !ds_s;
    wire wr_now = mot_now ? (ds_s && !rw_s) : !rw_s;
    logic rd_prev, wr_prev;
    always_ff @(posedge clk) begin
        rd_prev <= rd_now && !por;
        wr_prev <= wr_now && !por;
    end
    // the access completes as the strobe that carried it ends
    wire rd_end  = rd_prev && !rd_now && !ce_p;
    wire wr_end  = wr_prev && !wr_now && !ce_p;
    wire acc     = rd_end || wr_end;

    logic [7:0] core_dout;
    logic       core_oe;
    wire        osc_en = osc_s[1] && !osc_s[2];

    mc146818 core (
        .clk, .rst(por), .osc_en, .osc1,
        .reset_n(res_s[1]), .ps(ps_s[1]), .ckfs,
        .cs(acc ? 1'b1 : (!ce_s && (rd_now || wr_now))),
        .acc,
        .rw(acc ? rd_end : rd_now),
        .addr(a_lat), .din(ad_p),
        .dout(core_dout), .dout_oe(core_oe),
        .irq_pull, .sqw, .ckout
    );

    // Driven while the read strobe is asserted on the pin AND after the
    // synchroniser (so the drivers turn off as the pin is released, not
    // two core clocks later) and /CE is low on the pin.
    wire rd_pin = mot_now ? (ds && rw) : !ds;
    assign ad_out = core_dout;
    assign ad_oe  = rd_pin && rd_now && !ce_n && !ce_s && core_oe;
endmodule

`default_nettype wire
