// i8259a.sv - Intel 8259A Programmable Interrupt Controller, functional
// core.
//
// Source: the 8259A/8259A-2/8259A-8 data sheet in the 1983 Intel
// Microprocessors and Peripherals Handbook, pp. 2-120..2-137 (page
// numbers below are the handbook's). doc/i8259a.md has every fact with
// its page and the list of what no page settles.
//
// ONE CLOCK, NO TICK. The 8259A has no clock ("Circuitry is static,
// requiring no clock input", p. 2-120): everything it does is done by a
// /WR, /RD or /INTA strobe, or by an IR line moving. Here the strobes are
// one-clk inputs (i8259a_bus.sv makes them from the real pins) and the IR
// lines are levels sampled on every `clk` through rc_sync.
//
// BUS. `cs` with `wr` (one clk) writes `din` at `a0`; `cs` with `rd` (one
// clk) is a read, whose only side effect is the poll command's. `dout`
// is combinational from the state and `a0`, so a host can look first;
// `dout_oe` is true on the strobe clock of a read or of an INTA pulse
// this chip answers. `inta` (one clk) is one /INTA pulse: INTA is
// independent of /CS (p. 2-121).
//
// WRITES (p. 2-125, Figures 7 and 8, pp. 2-127, 2-129):
//   A0 = 0, D4 = 1            ICW1 (starts initialisation)
//   A0 = 1 after ICW1         ICW2, then ICW3 if SNGL = 0, then ICW4 if IC4 = 1
//   A0 = 1 otherwise          OCW1, the mask register
//   A0 = 0, D4 = 0, D3 = 0    OCW2: R SL EOI 0 0 L2 L1 L0
//   A0 = 0, D4 = 0, D3 = 1    OCW3: 0 ESMM SMM 0 1 P RR RIS
// READS (p. 2-132): A0 = 1 the IMR; A0 = 0 the IRR or the ISR as the
// last OCW3 with RR = 1 chose; after an OCW3 with P = 1 the next read, at
// either address, is the poll word, I 0 0 0 0 W2 W1 W0 (p. 2-131).
//
// THE PRIORITY CELL (Figure 9, p. 2-131), per IR line:
//   * the EDGE SENSE latch is SET while IR is low and CLEARED by "set
//     ISR" for its level or by the master clear of ICW1. Set wins while
//     IR is low, so ICW1 leaves an input that is low armed and one that
//     is high disarmed: that one must go low and high again before it
//     requests (p. 2-125 (a): "an interrupt request (IR) input must make
//     a low-to-high transition to generate an interrupt");
//   * the REQUEST latch (the IRR bit) is a transparent latch of
//     IR AND (LTIM OR edge sense), held while FREEZE is active -- during
//     an INTA sequence (first pulse to last) and from a poll command's
//     write to its read (p. 2-131, Figure 9 notes). A request that goes
//     away before the first INTA is therefore gone, and the INTA gets the
//     DEFAULT IR7 (p. 2-132);
//   * IRR AND NOT IMR goes to the priority resolver.
//
// THE RESOLVER. `lowest` is the bottom-priority level (7 after ICW1,
// p. 2-125 (c)); priority runs lowest+1 (highest) round to lowest
// (p. 2-130). A request is eligible when its level is higher than every
// in-service level that blocks: in special mask mode only ISR bits whose
// mask bit is clear block (p. 2-131, and the note on p. 2-130 that a
// masked IS bit is not cleared by a non-specific EOI in that mode); in
// special fully nested mode a master's in-service SLAVE input does not
// block a new request on that same input (p. 2-133 (a)). INT is "a valid
// interrupt request" (p. 2-121): any eligible request.
//
// THE INTA SEQUENCE (p. 2-124, 2-125). Two pulses with uPM = 1 (8086),
// three with uPM = 0 (MCS-80/85):
//   pulse 1  the master (or a single chip) resolves, sets the ISR bit,
//            clears the IRR bit and the edge sense latch, and freezes; if
//            nothing is eligible it takes level 7 and sets no ISR bit
//            (DEFAULT IR7, p. 2-124). A master whose level has a slave
//            (ICW3) puts the level on CAS2..0 until the last pulse
//            (p. 2-133), otherwise CAS stays 000. MCS-80: the master
//            drives CALL, 0xCD.
//   pulse 2  8086: the vector, {T7..T3, level}; MCS-80: the low address,
//            {A7 A6 A5, level, 00} at interval 4 (ADI = 1) or
//            {A7 A6, level, 000} at interval 8 (ADI = 0).
//   pulse 3  MCS-80: the high address, ICW2.
// Bytes 2 and 3 come from the master unless its level has a slave; then
// from the slave whose ID (ICW3 bits 2..0) equals CAS. A slave resolves
// and sets its ISR on the pulse at which it is first selected (pulse 2;
// CAS is set up before it, p. 2-134 TCVIAL). AEOI performs a non-specific
// EOI at the last pulse (p. 2-130).
//
// MASTER OR SLAVE: SP/EN when not buffered (1 = master), ICW4 M/S when
// buffered; then SP/EN is the buffer enable output, low whenever the data
// bus is driven (p. 2-126, 2-133). CAS2..0 are outputs on a master and
// inputs on a slave (p. 2-121). With SNGL = 1 there is no cascade.
//
// RESET. The 8259A has no reset pin; `rst` gives every register the value
// ICW1 with IC4 = 0 would, and clears the ISR (UNVERIFIED: the power-on
// state is not in the data sheet; software must initialise the part).
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module i8259a (
    input  var logic       clk,
    input  var logic       rst,        // synchronous, active high

    // processor bus (i8259a_bus.sv has the real strobes)
    input  var logic       cs,
    input  var logic       a0,
    input  var logic       rd,         // with cs: a read, one clk
    input  var logic       wr,         // with cs: a write, one clk
    input  var logic [7:0] din,
    output var logic [7:0] dout,
    output var logic       dout_oe,    // this chip drives D7..D0 now
    input  var logic       inta,       // one /INTA pulse, one clk

    input  var logic [7:0] ir,         // IR7..IR0 pin levels
    output var logic       intr,       // the INT pin, 1 = high

    input  var logic [2:0] cas_in,     // CAS2..0 as seen on the pins
    output var logic [2:0] cas_out,
    output var logic       cas_oe,     // a master drives CAS2..0

    input  var logic       sp_in,      // SP/EN pin level (not buffered)
    output var logic       en_out,     // SP/EN level when buffered: 0 = enable
    output var logic       en_oe       // buffered mode: SP/EN is an output
);
    // ---- IR lines ------------------------------------------------------

    logic [7:0] ir_s;
    for (genvar i = 0; i < 8; i++) begin : g_ir
        rc_sync u_ir (.clk, .rst, .tick(1'b1), .pin(ir[i]),
                      .level(), .now(ir_s[i]), .rise(), .fall());
    end

    // ---- state ---------------------------------------------------------

    localparam logic [1:0] S_READY = 2'd0, S_ICW2 = 2'd1, S_ICW3 = 2'd2, S_ICW4 = 2'd3;
    logic [1:0] ist;                    // which ICW an A0 = 1 write is
    logic [2:0] a75;                    // ICW1 D7..D5: A7..A5
    logic       ltim, adi, sngl, ic4;   // ICW1
    logic [7:0] icw2;                   // A15..A8 / T7..T3
    logic [7:0] icw3;                   // master: slave map; slave: ID
    logic       sfnm, bufm, ms, aeoi, upm;   // ICW4
    logic [7:0] imr, isr, irr, edge_l;
    logic [2:0] lowest;                 // bottom priority level
    logic       smm, ris, poll, raeoi;
    logic       frozen;                 // FREEZE (Figure 9)
    logic [1:0] seq;                    // INTA pulses taken so far
    logic [2:0] ack_lvl;                // the level this sequence acknowledged
    logic       ack_slave;              // master: that level has a slave
    logic [2:0] cas_q;

    wire master = bufm ? ms : sp_in;
    wire casc   = !sngl;
    wire slave  = casc && !master;

    // ---- the priority resolver -----------------------------------------
    //
    // Position k (0 = highest) is level lowest+1+k, modulo 8.

    function automatic logic [2:0] lvl_at(input logic [2:0] low, input logic [2:0] k);
        lvl_at = low + 3'd1 + k;
    endfunction

    wire [7:0] req = irr & ~imr;
    wire [7:0] blk = smm ? (isr & ~imr) : isr;
    wire [7:0] sfn = (sfnm && casc && master) ? icw3 : 8'h00;

    logic       res_v;          // something is eligible
    logic [2:0] res_l;          // its level
    always_comb begin
        logic stop;
        res_v = 1'b0;
        res_l = 3'd7;
        stop  = 1'b0;
        for (int k = 0; k < 8; k++) begin
            logic [2:0] l;
            l = lvl_at(lowest, 3'(k));
            if (!stop && !res_v) begin
                if (req[l] && (!blk[l] || sfn[l])) begin
                    res_v = 1'b1;
                    res_l = l;
                end else if (blk[l]) begin
                    stop = 1'b1;
                end
            end
        end
    end

    assign intr = res_v;

    // the highest-priority set bit of `v`, for a non-specific EOI
    function automatic logic [3:0] top_of(input logic [7:0] v, input logic [2:0] low);
        top_of = 4'b0000;
        for (int k = 7; k >= 0; k--)
            if (v[lvl_at(low, 3'(k))]) top_of = {1'b1, lvl_at(low, 3'(k))};
    endfunction

    // ---- the INTA sequence ---------------------------------------------

    wire       last_n   = upm ? (seq == 2'd1) : (seq == 2'd2);  // this pulse is the last
    wire       p1       = inta && seq == 2'd0;
    wire       sel      = slave && cas_in == icw3[2:0];
    // the acknowledge: the master's on pulse 1, a selected slave's on pulse 2
    wire       ack_now  = (p1 && !slave) || (inta && seq == 2'd1 && sel);
    wire [2:0] lvl_now  = res_v ? res_l : 3'd7;
    wire [7:0] set_isr  = (ack_now && res_v) ? (8'h01 << res_l) : 8'h00;
    wire [2:0] vec_lvl  = (slave && seq == 2'd1) ? lvl_now : ack_lvl;

    // who drives pulses 2 and 3
    wire drv_hi = slave ? sel : !ack_slave;

    logic [7:0] vec;
    logic       vec_oe;
    always_comb begin
        vec    = 8'h00;
        vec_oe = 1'b0;
        if (inta) begin
            if (seq == 2'd0) begin
                vec    = 8'hCD;                 // CALL (p. 2-125)
                vec_oe = !upm && !slave;
            end else if (seq == 2'd1) begin
                vec_oe = drv_hi;
                if (upm)      vec = {icw2[7:3], vec_lvl};
                else if (adi) vec = {a75, vec_lvl, 2'b00};
                else          vec = {a75[2:1], vec_lvl, 3'b000};
            end else begin
                vec    = icw2;
                vec_oe = !upm && drv_hi;
            end
        end
    end

    // ---- end of interrupt ----------------------------------------------

    wire       w_ocw2 = cs && wr && !a0 && !din[4] && !din[3];
    wire       w_ocw3 = cs && wr && !a0 && !din[4] &&  din[3];
    wire       w_icw1 = cs && wr && !a0 &&  din[4];
    wire       w_a1   = cs && wr &&  a0;
    wire       r_poll = cs && rd && poll;

    // the ISR as it stands after this clock's acknowledge
    wire [7:0] isr_a  = isr | set_isr | (r_poll && res_v ? (8'h01 << res_l) : 8'h00);
    wire [7:0] eoi_of = smm ? (isr_a & ~imr) : isr_a;
    wire [3:0] ns_top = top_of(eoi_of, lowest);
    wire       aeoi_now = inta && last_n && aeoi && !(slave && !sel);

    // ---- reads ---------------------------------------------------------

    always_comb begin
        if (inta) begin
            dout    = vec;
            dout_oe = vec_oe;
        end else begin
            if (poll)    dout = {res_v, 4'b0000, res_v ? res_l : 3'd0};
            else if (a0) dout = imr;
            else         dout = ris ? isr : irr;
            dout_oe = cs && rd;
        end
    end

    assign cas_out = cas_q;
    assign cas_oe  = master;
    assign en_oe   = bufm;
    assign en_out  = !dout_oe;

    // ---- the registers -------------------------------------------------

    wire [7:0] ack_m   = set_isr | (r_poll && res_v ? (8'h01 << res_l) : 8'h00);
    wire [7:0] edge_n  = ~ir_s | (edge_l & ~(w_icw1 ? 8'hFF : ack_m));
    wire       ltim_n  = w_icw1 ? din[3] : ltim;
    wire       hold    = frozen || p1;

    always_ff @(posedge clk) begin
        if (rst) begin
            ist <= S_READY;
            {a75, ltim, adi, sngl, ic4} <= '0;
            icw2 <= '0;
            icw3 <= 8'h07;
            {sfnm, bufm, ms, aeoi, upm} <= '0;
            imr <= '0; isr <= '0; irr <= '0;
            edge_l <= '0;
            lowest <= 3'd7;
            {smm, ris, poll, raeoi, frozen} <= '0;
            seq <= '0;
            ack_lvl <= 3'd7;
            ack_slave <= 1'b0;
            cas_q <= '0;
        end else begin
            // request latches
            edge_l <= edge_n;
            irr    <= hold ? (irr & ~ack_m) : (ir_s & (ltim_n ? 8'hFF : edge_n));

            // the INTA sequence
            if (inta) begin
                if (last_n) begin
                    seq    <= '0;
                    frozen <= 1'b0;
                    cas_q  <= '0;
                end else begin
                    seq <= seq + 2'd1;
                end
                if (p1) begin
                    frozen <= 1'b1;
                    if (!slave) begin
                        ack_lvl   <= lvl_now;
                        ack_slave <= casc && master && icw3[lvl_now];
                        cas_q     <= (casc && master && icw3[lvl_now]) ? lvl_now : 3'd0;
                    end
                end
                if (ack_now && slave) ack_lvl <= lvl_now;
            end

            isr <= isr_a;
            if (aeoi_now && ns_top[3]) begin
                isr[ns_top[2:0]] <= 1'b0;
                if (raeoi) lowest <= ns_top[2:0];
            end

            // the poll command's read
            if (r_poll) begin
                poll   <= 1'b0;
                frozen <= 1'b0;
            end

            if (w_icw1) begin
                // p. 2-125 (a)..(f); the edge sense latches are cleared above
                ist  <= S_ICW2;
                a75  <= din[7:5];
                ltim <= din[3];
                adi  <= din[2];
                sngl <= din[1];
                ic4  <= din[0];
                imr  <= '0;
                lowest <= 3'd7;
                icw3 <= 8'h07;
                smm  <= 1'b0;
                ris  <= 1'b0;
                poll <= 1'b0;
                if (poll) frozen <= 1'b0;
                if (!din[0]) {sfnm, bufm, ms, aeoi, upm} <= '0;
            end else if (w_a1) begin
                case (ist)
                    S_ICW2: begin
                        icw2 <= din;
                        ist  <= !sngl ? S_ICW3 : ic4 ? S_ICW4 : S_READY;
                    end
                    S_ICW3: begin
                        icw3 <= din;
                        ist  <= ic4 ? S_ICW4 : S_READY;
                    end
                    S_ICW4: begin
                        {sfnm, bufm, ms, aeoi, upm} <= din[4:0];
                        ist <= S_READY;
                    end
                    default: imr <= din;
                endcase
            end else if (w_ocw2) begin
                // R SL EOI (Figure 8)
                case (din[7:5])
                    3'b001, 3'b101: begin       // non-specific EOI, and rotate on it
                        if (ns_top[3]) begin
                            isr[ns_top[2:0]] <= 1'b0;
                            if (din[7]) lowest <= ns_top[2:0];
                        end
                    end
                    3'b011: isr[din[2:0]] <= 1'b0;          // specific EOI
                    3'b111: begin                           // rotate on specific EOI
                        isr[din[2:0]] <= 1'b0;
                        lowest <= din[2:0];
                    end
                    3'b110: lowest <= din[2:0];             // set priority
                    3'b100: raeoi <= 1'b1;                  // rotate in AEOI, set
                    3'b000: raeoi <= 1'b0;                  // rotate in AEOI, clear
                    default: ;                              // 010: no operation
                endcase
            end else if (w_ocw3) begin
                if (din[6]) smm <= din[5];
                if (din[1]) ris <= din[0];
                if (din[2]) begin
                    poll   <= 1'b1;
                    frozen <= 1'b1;
                end
            end
        end
    end
endmodule

`default_nettype wire
