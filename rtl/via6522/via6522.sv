// via6522.sv - 6522 Versatile Interface Adapter, functional core.
//
// One clock. Everything the real part does on a PHI2 edge happens here
// on a `phi2_en` tick: the timers count, the pins are sampled, and a bus
// access completes (its side effects -- clearing a flag on a read,
// loading a counter on a write -- land on the tick on which `cs` is
// high). `dout` is combinational from the current state, so a host reads
// it before the tick and the read's side effects follow on the tick, as
// they do on the part.
//
// Pins are in/out/oe triples; there is no tristate below the pad layer.
// /IRQ is open drain on the NMOS parts, so it is reported as `irq_pull`
// (1 = this chip is pulling the line low) and the board owns the
// wired-OR.
//
// Two parameters remove the counter blocks for the IOSB's second VIA,
// which is a VIA core with no timers and no shift register (see
// doc/iosb.md): registers 4..10 then read zero and ignore writes, and
// IFR bits 2, 5 and 6 never set.
//
// Register numbers (RS3..RS0):
//   0 ORB/IRB   1 ORA/IRA   2 DDRB   3 DDRA
//   4 T1C-L     5 T1C-H     6 T1L-L  7 T1L-H
//   8 T2C-L     9 T2C-H     A SR     B ACR
//   C PCR       D IFR       E IER    F ORA/IRA, no handshake
//
// Timing, in PHI2 ticks after the tick on which T1C-H is written with
// the latch holding N: the counter reads N on that tick's following
// cycle, reaches 0 N ticks later, shows FFFF on the next tick and sets
// IFR6 there (N+1 ticks after the write). In free-running mode the
// following tick reloads N, so interrupts are N+2 ticks apart. Timer 2
// in timed mode behaves the same way for its single interrupt.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module via6522 #(
    parameter bit HAS_TIMERS = 1'b1,  // T1, T2 and their registers
    parameter bit HAS_SR     = 1'b1,  // the shift register
    // IFR bit 0 READS the live state of CA2 (pin low = 1) instead of the
    // latched edge flag. The IOSB's VIA2 does this for the SCSI DRQ line
    // (QEMU hw/misc/mac_via.c, mos6522_q800_via2_read); the latched flag
    // still exists and still drives /IRQ.
    parameter bit IFR0_LIVE  = 1'b0
) (
    input  var logic       clk,
    input  var logic       rst,        // synchronous, active high (/RES)
    input  var logic       phi2_en,    // one clk per PHI2 period

    // processor bus
    input  var logic       cs,         // CS1 & !CS2, decoded
    input  var logic       rw,         // 1 = read
    input  var logic [3:0] rs,
    input  var logic [7:0] din,
    output var logic [7:0] dout,
    output var logic       dout_oe,    // this chip is driving D7..D0

    // port A
    input  var logic [7:0] pa_in,
    output var logic [7:0] pa_out,
    output var logic [7:0] pa_oe,
    input  var logic       ca1,
    input  var logic       ca2_in,
    output var logic       ca2_out,
    output var logic       ca2_oe,

    // port B
    input  var logic [7:0] pb_in,
    output var logic [7:0] pb_out,
    output var logic [7:0] pb_oe,
    input  var logic       cb1_in,
    output var logic       cb1_out,
    output var logic       cb1_oe,
    input  var logic       cb2_in,
    output var logic       cb2_out,
    output var logic       cb2_oe,

    output var logic       irq_pull    // 1 = pulling /IRQ low
);

    // ---- pin synchronisers ---------------------------------------------
    //
    // Port pins are READ through the metastability flops only (`now`):
    // the 6522 returns the pin level during the read cycle itself, so a
    // change made just before a read must show. Control lines and PB6
    // are edge-detected, sampled once per PHI2 tick.

    logic [7:0] pa_lvl, pb_lvl;
    logic       pb6_fall;
    logic       ca1_r, ca1_f, ca2_r, ca2_f, cb1_r, cb1_f, cb2_r, cb2_f;
    logic       cb2_lvl, ca2_lvl;

    for (genvar i = 0; i < 8; i++) begin : g_pa
        rc_sync u (.clk, .rst, .tick(phi2_en), .pin(pa_in[i]),
                   .level(), .now(pa_lvl[i]), .rise(), .fall());
    end
    for (genvar i = 0; i < 8; i++) begin : g_pb
        if (i == 6) begin : g_pb6
            rc_sync u (.clk, .rst, .tick(phi2_en), .pin(pb_in[i]),
                       .level(), .now(pb_lvl[i]), .rise(), .fall(pb6_fall));
        end else begin : g_other
            rc_sync u (.clk, .rst, .tick(phi2_en), .pin(pb_in[i]),
                       .level(), .now(pb_lvl[i]), .rise(), .fall());
        end
    end
    rc_sync u_ca1 (.clk, .rst, .tick(phi2_en), .pin(ca1),
                   .level(), .now(), .rise(ca1_r), .fall(ca1_f));
    rc_sync u_ca2 (.clk, .rst, .tick(phi2_en), .pin(ca2_in),
                   .level(ca2_lvl), .now(), .rise(ca2_r), .fall(ca2_f));
    rc_sync u_cb1 (.clk, .rst, .tick(phi2_en), .pin(cb1_in),
                   .level(), .now(), .rise(cb1_r), .fall(cb1_f));
    rc_sync u_cb2 (.clk, .rst, .tick(phi2_en), .pin(cb2_in),
                   .level(cb2_lvl), .now(), .rise(cb2_r), .fall(cb2_f));

    // ---- registers -------------------------------------------------------

    logic [7:0]  ora, orb, ddra, ddrb, acr, pcr, ier;
    logic [6:0]  ifr;
    logic [7:0]  pa_latch, pb_latch;
    logic [15:0] t1_cnt;
    logic [7:0]  t1_ll, t1_lh, t2_ll;
    logic        t1_armed, t1_reload, t1_pb7;
    logic [15:0] t2_cnt;
    logic        t2_armed, t2_lo_reload;
    logic [7:0]  sr;
    logic [3:0]  sr_left;     // bits still to shift
    logic        sr_run;      // internal-clock shift in progress
    logic        sr_clk;      // the shift clock driven on CB1 (idles high)
    logic        sr_bit;      // the bit driven on CB2 in shift-out modes
    logic        ca2_o, cb2_o, ca2_pulse, cb2_pulse;

    // ---- decode ----------------------------------------------------------

    wire acc = phi2_en && cs;
    wire rd  = acc &&  rw;
    wire wr  = acc && !rw;

    wire [2:0] ca2_mode = pcr[3:1];
    wire [2:0] cb2_mode = pcr[7:5];
    wire [2:0] sr_mode  = HAS_SR ? acr[4:2] : 3'd0;

    // CA2/CB2 are inputs in modes 0..3; modes 1 and 3 are "independent",
    // so an access to the port does not clear their flag.
    wire ca2_indep = !ca2_mode[2] && ca2_mode[0];
    wire cb2_indep = !cb2_mode[2] && cb2_mode[0];

    wire ca1_act = pcr[0] ? ca1_r : ca1_f;
    wire cb1_act = pcr[4] ? cb1_r : cb1_f;
    wire ca2_act = !ca2_mode[2] && (ca2_mode[1] ? ca2_r : ca2_f);
    // In a shift-register mode CB2 belongs to the shifter, not to PCR.
    wire cb2_act = !cb2_mode[2] && sr_mode == 3'd0 &&
                   (cb2_mode[1] ? cb2_r : cb2_f);

    // port A access with handshake (register 1 only, not F)
    wire ora_acc = acc && (rs == 4'h1);
    wire orb_acc = acc && (rs == 4'h0);
    wire orb_wr  = wr  && (rs == 4'h0);

    // ---- shift register clocking ----------------------------------------

    wire sr_t2   = sr_mode == 3'd1 || sr_mode == 3'd4 || sr_mode == 3'd5;
    wire sr_phi2 = sr_mode == 3'd2 || sr_mode == 3'd6;
    wire sr_ext  = sr_mode == 3'd3 || sr_mode == 3'd7;
    wire sr_out  = sr_mode[2];
    wire sr_acc  = acc && (rs == 4'hA) && HAS_SR;

    // T2's low byte doubles as the shift-rate divider in modes 1, 4, 5.
    wire t2_lo_event = HAS_TIMERS && sr_t2 && phi2_en && !t2_lo_reload &&
                       t2_cnt[7:0] == 8'd0;
    // One edge of the internal shift clock per event: every tick at PHI2
    // rate, every T2 low-byte underflow otherwise. Mode 4 never stops.
    wire sr_edge = (sr_run || sr_mode == 3'd4) &&
                   ((sr_phi2 && phi2_en) || t2_lo_event);

    // ---- interrupt sources (combinational pulses on the tick) ------------

    wire t1_hit = HAS_TIMERS && phi2_en && !t1_reload &&
                  !(wr && (rs == 4'h5)) && t1_cnt == 16'd0 &&
                  (t1_armed || acr[6]);
    wire t2_timed_hit = HAS_TIMERS && !acr[5] && !sr_t2 && phi2_en &&
                        !(wr && (rs == 4'h9)) && t2_cnt == 16'd0 && t2_armed;
    wire t2_pulse_hit = HAS_TIMERS && acr[5] && !sr_t2 && pb6_fall &&
                        !(wr && (rs == 4'h9)) && t2_cnt == 16'd1 && t2_armed;

    // External-clock modes count bits modulo 8 and interrupt on every
    // eighth. A count left at 0 by a finished internal-clock transfer
    // means a fresh byte.
    wire [3:0] sr_left_eff  = (sr_left == 4'd0) ? 4'd8 : sr_left;
    wire [3:0] sr_left_next = (sr_left_eff == 4'd1) ? 4'd8 : sr_left_eff - 4'd1;

    logic sr_done;  // set below by the shifter on its last bit
    always_comb begin
        sr_done = 1'b0;
        if (HAS_SR && !sr_acc) begin
            if (sr_ext) begin
                if (sr_left_eff == 4'd1 &&
                    ((sr_mode == 3'd3 && cb1_r) || (sr_mode == 3'd7 && cb1_f)))
                    sr_done = 1'b1;
            end else if (sr_edge && sr_mode != 3'd4 && !sr_clk &&
                         sr_left == 4'd0) begin
                // the rising edge that ends the eighth bit
                sr_done = 1'b1;
            end
        end
    end

    wire [6:0] ifr_set = {t1_hit, t2_timed_hit | t2_pulse_hit, cb1_act,
                          cb2_act, sr_done, ca1_act, ca2_act};

    // Flags cleared by this tick's access. A source that fires on the
    // same tick wins (ifr_set is ORed in after the clear).
    logic [6:0] ifr_clr;
    always_comb begin
        ifr_clr = 7'd0;
        if (ora_acc) begin
            ifr_clr[1] = 1'b1;
            ifr_clr[0] = !ca2_indep;
        end
        if (orb_acc) begin
            ifr_clr[4] = 1'b1;
            ifr_clr[3] = !cb2_indep;
        end
        if (HAS_TIMERS) begin
            if (rd && (rs == 4'h4)) ifr_clr[6] = 1'b1;
            if (wr && ((rs == 4'h5) || (rs == 4'h7))) ifr_clr[6] = 1'b1;
            if (rd && (rs == 4'h8)) ifr_clr[5] = 1'b1;
            if (wr && (rs == 4'h9)) ifr_clr[5] = 1'b1;
        end
        if (sr_acc) ifr_clr[2] = 1'b1;
        if (wr && (rs == 4'hD)) ifr_clr = ifr_clr | din[6:0];
    end

    // ---- sequential --------------------------------------------------------

    always_ff @(posedge clk) begin
        if (rst) begin
            // /RES clears every register except the timers, the latches
            // and the shift register (datasheet: "all internal registers
            // except T1, T2 and SR are cleared").
            ora <= '0; orb <= '0; ddra <= '0; ddrb <= '0;
            acr <= '0; pcr <= '0; ier <= '0; ifr <= '0;
            pa_latch <= '0; pb_latch <= '0;
            t1_armed <= 1'b0; t1_reload <= 1'b0; t1_pb7 <= 1'b1;
            t2_armed <= 1'b0; t2_lo_reload <= 1'b0;
            sr_left <= 4'd8; sr_run <= 1'b0; sr_clk <= 1'b1; sr_bit <= 1'b1;
            ca2_o <= 1'b1; cb2_o <= 1'b1; ca2_pulse <= 1'b0; cb2_pulse <= 1'b0;
        end else begin
            if (phi2_en)
                ifr <= (ifr & ~ifr_clr) | ifr_set;

            // input latches
            if (ca1_act) pa_latch <= pa_lvl;
            if (cb1_act) pb_latch <= pb_lvl;

            // ---- register writes ----
            if (wr) begin
                unique case (rs)
                    4'h0: orb <= din;
                    4'h1, 4'hF: ora <= din;
                    4'h2: ddrb <= din;
                    4'h3: ddra <= din;
                    4'h4, 4'h6: if (HAS_TIMERS) t1_ll <= din;
                    4'h5, 4'h7: if (HAS_TIMERS) t1_lh <= din;
                    4'h8: if (HAS_TIMERS) t2_ll <= din;
                    4'h9: ;  // below, with the counter
                    4'hA: if (HAS_SR) sr <= din;
                    4'hB: acr <= din;
                    4'hC: pcr <= din;
                    4'hD: ;  // IFR: handled through ifr_clr
                    4'hE: ier <= din[7] ? (ier | {1'b0, din[6:0]})
                                        : (ier & ~{1'b0, din[6:0]});
                endcase
            end

            // ---- timer 1 ----
            if (HAS_TIMERS && phi2_en) begin
                if (wr && (rs == 4'h5)) begin
                    t1_cnt    <= {din, t1_ll};
                    t1_armed  <= 1'b1;
                    t1_reload <= 1'b0;
                    t1_pb7    <= 1'b0;
                end else if (t1_reload) begin
                    t1_cnt    <= {t1_lh, t1_ll};
                    t1_reload <= 1'b0;
                end else begin
                    if (t1_cnt == 16'd0) begin
                        if (acr[6]) begin
                            t1_reload <= 1'b1;
                            t1_pb7    <= ~t1_pb7;
                        end else if (t1_armed) begin
                            t1_armed <= 1'b0;
                            t1_pb7   <= 1'b1;
                        end
                    end
                    t1_cnt <= t1_cnt - 16'd1;
                end
            end

            // ---- timer 2 ----
            if (HAS_TIMERS) begin
                if (wr && (rs == 4'h9)) begin
                    t2_cnt   <= {din, t2_ll};
                    t2_armed <= 1'b1;
                    t2_lo_reload <= 1'b0;
                end else if (sr_t2) begin
                    // low byte is the shift-rate divider: N..0, FF, N..
                    if (phi2_en) begin
                        if (t2_lo_reload) begin
                            t2_cnt[7:0]  <= t2_ll;
                            t2_lo_reload <= 1'b0;
                        end else begin
                            if (t2_cnt[7:0] == 8'd0)
                                t2_lo_reload <= 1'b1;
                            t2_cnt[7:0] <= t2_cnt[7:0] - 8'd1;
                        end
                    end
                end else if (acr[5]) begin
                    if (pb6_fall) begin
                        if (t2_cnt == 16'd1 && t2_armed)
                            t2_armed <= 1'b0;
                        t2_cnt <= t2_cnt - 16'd1;
                    end
                end else if (phi2_en) begin
                    if (t2_cnt == 16'd0 && t2_armed)
                        t2_armed <= 1'b0;
                    t2_cnt <= t2_cnt - 16'd1;
                end
            end

            // ---- shift register ----
            if (HAS_SR) begin
                if (sr_acc) begin
                    sr_left <= 4'd8;
                    sr_run  <= !sr_ext && sr_mode != 3'd0;
                end else if (sr_ext) begin
                    if (sr_mode == 3'd3 && cb1_r) begin
                        sr <= {sr[6:0], cb2_lvl};
                        sr_left <= sr_left_next;
                    end
                    if (sr_mode == 3'd7 && cb1_f) begin
                        sr_bit  <= sr[7];
                        sr      <= {sr[6:0], sr[7]};
                        sr_left <= sr_left_next;
                    end
                end else if (sr_edge) begin
                    if (sr_clk) begin
                        // falling edge: shift-out modes present the next bit
                        sr_clk <= 1'b0;
                        if (sr_out) begin
                            sr_bit <= sr[7];
                            sr     <= {sr[6:0], sr[7]};
                        end
                        if (sr_left != 4'd0) sr_left <= sr_left - 4'd1;
                    end else begin
                        // rising edge: shift-in modes sample CB2
                        sr_clk <= 1'b1;
                        if (!sr_out)
                            sr <= {sr[6:0], cb2_lvl};
                        if (sr_left == 4'd0 && sr_mode != 3'd4)
                            sr_run <= 1'b0;
                    end
                end
                if (sr_mode == 3'd0 || sr_ext) begin
                    sr_clk <= 1'b1;
                    if (!sr_acc) sr_run <= 1'b0;
                end
            end

            // ---- CA2 / CB2 outputs ----
            if (phi2_en) begin
                ca2_pulse <= 1'b0;
                cb2_pulse <= 1'b0;
                if (ca2_mode == 3'd4) begin
                    if (ora_acc) ca2_o <= 1'b0;
                    else if (ca1_act) ca2_o <= 1'b1;
                end else if (ca2_mode == 3'd5) begin
                    ca2_pulse <= ora_acc;
                end
                if (cb2_mode == 3'd4) begin
                    if (orb_wr) cb2_o <= 1'b0;
                    else if (cb1_act) cb2_o <= 1'b1;
                end else if (cb2_mode == 3'd5) begin
                    cb2_pulse <= orb_wr;
                end
            end
        end
    end

    // ---- outputs ---------------------------------------------------------

    wire [6:0] act = ifr & ier[6:0];
    assign irq_pull = |act;

    assign pa_out = ora;
    assign pa_oe  = ddra;
    assign pb_out = {(HAS_TIMERS && acr[7]) ? t1_pb7 : orb[7], orb[6:0]};
    assign pb_oe  = {ddrb[7] | (HAS_TIMERS && acr[7]), ddrb[6:0]};

    always_comb begin
        ca2_oe  = ca2_mode[2];
        unique case (ca2_mode)
            3'd4:    ca2_out = ca2_o;
            3'd5:    ca2_out = !ca2_pulse;
            3'd6:    ca2_out = 1'b0;
            default: ca2_out = 1'b1;
        endcase
        cb1_oe  = sr_t2 || sr_phi2;
        cb1_out = sr_clk;
        if (sr_out) begin
            cb2_oe  = 1'b1;
            cb2_out = sr_bit;
        end else if (sr_mode != 3'd0) begin
            cb2_oe  = 1'b0;
            cb2_out = 1'b1;
        end else begin
            cb2_oe = cb2_mode[2];
            unique case (cb2_mode)
                3'd4:    cb2_out = cb2_o;
                3'd5:    cb2_out = !cb2_pulse;
                3'd6:    cb2_out = 1'b0;
                default: cb2_out = 1'b1;
            endcase
        end
    end

    // ---- read data ---------------------------------------------------------

    wire [7:0] pa_val = acr[0] ? pa_latch : pa_lvl;
    wire [7:0] pb_val = acr[1] ? pb_latch : pb_lvl;

    always_comb begin
        unique case (rs)
            4'h0: dout = (orb & ddrb) | (pb_val & ~ddrb);
            4'h1, 4'hF: dout = pa_val;
            4'h2: dout = ddrb;
            4'h3: dout = ddra;
            4'h4: dout = HAS_TIMERS ? t1_cnt[7:0]  : 8'h00;
            4'h5: dout = HAS_TIMERS ? t1_cnt[15:8] : 8'h00;
            4'h6: dout = HAS_TIMERS ? t1_ll        : 8'h00;
            4'h7: dout = HAS_TIMERS ? t1_lh        : 8'h00;
            4'h8: dout = HAS_TIMERS ? t2_cnt[7:0]  : 8'h00;
            4'h9: dout = HAS_TIMERS ? t2_cnt[15:8] : 8'h00;
            4'hA: dout = HAS_SR ? sr : 8'h00;
            4'hB: dout = acr;
            4'hC: dout = pcr;
            4'hD: dout = {|act, ifr[6:1], IFR0_LIVE ? !ca2_lvl : ifr[0]};
            4'hE: dout = {1'b1, ier[6:0]};
        endcase
    end
    assign dout_oe = cs && rw;

endmodule

`default_nettype wire
