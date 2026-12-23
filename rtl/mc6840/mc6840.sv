// mc6840.sv - Motorola MC6840 programmable timer module (PTM), functional
// core.
//
// Source: "Programmable Timer Fundamentals and Applications", Motorola
// MC6840UM (AD-1), the MC6840 user's manual ("p." below is its page,
// chapter-page). doc/mc6840.md has every fact with its page and the list
// of what the manual does not settle.
//
// ONE CLOCK, ONE ENABLE. `e_en` is one `clk` per cycle of the bus clock
// E (the falling edge, where a 6800-family access completes). Everything
// in the part happens on it: register accesses, the internal clock
// ("INTERNAL CLOCK (ENABLE)", p.3-4), and the sampling of the external
// clock and gate pins, which the core reads only on `e_en` and compares
// with their level at the previous E. A level that does not last until
// the next E is not seen, and an edge is recognised at the E that first
// samples the new level. The real E cycle is mc6840_bus.sv; a C host
// drives these ports directly.
//
// `rst` is the /RESET pin (p.2-9, p.3-1): synchronous, active high, a
// level. While it is held the part is in hardware reset; the software
// reset (CR1 bit 0) it sets cannot be cleared until it goes away (p.3-5).
//
// Registers (Table 3-1, p.3-1), with RS2..0:
//   write: 0 CR3 (CR2 bit 0 = 0) or CR1 (= 1); 1 CR2; 2, 4, 6 the MSB
//          buffer; 3, 5, 7 timer 1, 2, 3 latches (MSB buffer : data)
//   read:  0 no operation; 1 status; 2, 4, 6 timer 1, 2, 3 counter MSB
//          (the LSB goes to the LSB buffer); 3, 5, 7 the LSB buffer
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module mc6840 (
    input  var logic       clk,
    input  var logic       rst,      // /RESET asserted: synchronous, active high
    input  var logic       e_en,     // one clk per E cycle (its falling edge)

    // processor bus, chip selects decoded
    input  var logic       cs,       // CS1 & !/CS0
    input  var logic       rw,       // 1 = read
    input  var logic [2:0] rs,       // RS2..RS0
    input  var logic [7:0] din,
    output var logic [7:0] dout,
    output var logic       dout_oe,  // this chip is answering a read

    // timer pins, index 0 = timer 1; levels as on the package
    input  var logic [2:0] c_n,      // /C1../C3 external clocks
    input  var logic [2:0] g_n,      // /G1../G3 gates
    output var logic [2:0] o,        // O1..O3
    output var logic       irq_pull  // /IRQ, open drain: 1 = pulling low
);

    // ---- access decode ---------------------------------------------------

    wire wr = e_en && cs && !rw;
    wire rd = e_en && cs &&  rw;

    logic [7:0] cr [3];              // CR1, CR2, CR3
    logic [7:0] msb_buf, lsb_buf;

    wire wr_cr13 = wr && rs == 3'd0;
    wire wr_cr2  = wr && rs == 3'd1;
    wire wr_msb  = wr && !rs[0] && rs != 3'd0;
    wire rd_sr   = rd && rs == 3'd1;

    // ---- control registers and the buffers (p.3-1, p.3-3, p.3-4) ---------
    //
    // Hardware reset clears every control bit except CR1 bit 0, which it
    // sets (p.3-1), so CR3 is the register at address 0 after it (p.3-3).
    // The MSB and LSB buffers change only when written over or on a
    // hardware reset (p.3-3); the value a reset leaves in them is not
    // given, and zero is assumed.

    always_ff @(posedge clk) begin
        if (rst) begin
            cr[0]   <= 8'h01;
            cr[1]   <= 8'h00;
            cr[2]   <= 8'h00;
            msb_buf <= 8'h00;
        end else begin
            if (wr_cr13) begin
                if (cr[1][0]) cr[0] <= din;
                else          cr[2] <= din;
            end
            if (wr_cr2) cr[1] <= din;
            if (wr_msb) msb_buf <= din;
        end
    end

    // Internal reset: all timers preset. It acts from the E of the write
    // that sets it, so the next access already sees its effect.
    wire ires     = cr[0][0];
    wire ires_set = wr_cr13 && cr[1][0] && din[0];
    wire preset   = rst || ires || ires_set;

    // ---- the pins as sampled at the previous E ---------------------------

    logic [2:0] c_q, g_q;
    always_ff @(posedge clk)
        if (rst || e_en) begin
            c_q <= c_n;
            g_q <= g_n;
        end

    // The clock and gate events of this E. A gate "goes low" (p.3-5..3-9)
    // on a high-to-low transition of /Gx. The manual does not say which
    // transition of /Cx is a count; this model counts high-to-low, the
    // pin's asserting edge (unverified, doc/mc6840.md).
    wire [2:0] g_fall = e_en ? (g_q & ~g_n) : 3'b000;
    wire [2:0] g_rise = e_en ? (~g_q & g_n) : 3'b000;
    wire [2:0] c_fall = e_en ? (c_q & ~c_n) : 3'b000;

    // ---- the three timers ------------------------------------------------

    logic [15:0] latch [3];
    logic [15:0] cnt   [3];
    logic [2:0]  flag, armed, outq, fired, ce, tos;
    logic [2:0]  presc;              // timer 3's divide-by-8 (CR3 bit 0)

    wire [2:0] rd_cnt;
    wire [2:0] wr_lat;
    wire [2:0] tick;
    wire [2:0] flag_set;
    wire [2:0] init_v, en_v, clk_ev_v;

    for (genvar i = 0; i < 3; i++) begin : g_t
        wire [7:0] c   = cr[i];
        wire       ext = !c[1];              // CRx1 = 0: external clock (p.3-4)
        wire       dual = c[2];              // CRx2 = 1: dual 8-bit (p.4-3)
        wire       meas = c[3];              // CRx3 = 1: frequency or pulse width comparison
        wire       wini = !c[4];             // CRx4 = 0: a latch write initialises (CRx3 = 0)
        wire       ss   = c[5];              // CRx5 = 1: single shot (CRx3 = 0) / ">" (CRx3 = 1)
        wire       pw   = c[4];              // with CRx3 = 1: pulse width comparison

        assign rd_cnt[i] = rd && rs == 3'(2 * i + 2);
        assign wr_lat[i] = wr && rs == 3'(2 * i + 3);
        wire [15:0] new_latch = {msb_buf, din};

        // Counter initialisation (p.3-2, p.3-5..3-9; the Reset term is
        // the internal reset, held below). In the comparison modes a
        // gate edge initialises only with no flag set, and the frequency
        // "<" mode only when no measurement is running or the last one
        // timed out: "This prevents initialization on the trailing edge of
        // a previous period measurement" (p.3-8).
        wire init = meas ? (g_fall[i] && !flag[i] && (ss || pw || !ce[i] || tos[i]))
                         : (g_fall[i] || (wr_lat[i] && wini));

        // Counter enable (p.3-5, p.3-6, p.3-8, p.3-9): continuous mode
        // counts while the gate is low; single shot always; the comparison
        // modes while their counter-enable flip-flop is set and there is
        // "no write to the Counter Latches".
        wire en = meas ? (ce[i] && !wr_lat[i]) : (ss || !g_n[i]);

        // A clock event: E itself, or a high-to-low /Cx. Timer 3's is
        // divided by eight with CR3 bit 0 (p.3-3).
        wire clk_ev = ext ? c_fall[i] : e_en;
        wire pre_ok;
        if (i == 2) begin : g_pre
            assign pre_ok = !c[0] || presc == 3'd7;
        end else begin : g_nopre
            assign pre_ok = 1'b1;
        end
        assign tick[i] = clk_ev && en && pre_ok && !init;
        assign init_v[i]   = init;
        assign en_v[i]     = en;
        assign clk_ev_v[i] = clk_ev;

        // Time out: one count after the counter holds zero (p.3-5). In
        // dual 8-bit operation the low byte counts the latch's low byte +
        // 1 clocks for each of the high byte's + 1 (p.3-6).
        wire lo_zero = cnt[i][7:0] == 8'h00;
        wire hi_zero = cnt[i][15:8] == 8'h00;
        wire to = tick[i] && lo_zero && hi_zero;

        // Interrupt flag: every time out in the continuous and single-shot
        // modes (p.3-5..3-8). In the comparison modes (p.3-8, p.3-9): "<"
        // when the period's second falling gate edge, or the pulse's rising
        // edge, comes before a time out; ">" at the time out.
        wire cmp_end = pw ? g_rise[i] : g_fall[i];
        assign flag_set[i] = meas ? (ss ? (to && ce[i])
                                        : (cmp_end && ce[i] && !tos[i] && !flag[i]))
                                  : to;

        always_ff @(posedge clk) begin
            if (rst) begin
                latch[i] <= 16'hffff;     // p.3-1
            end else if (wr_lat[i]) begin
                latch[i] <= new_latch;    // p.3-3: the MSB buffer goes with it
            end
        end

        always_ff @(posedge clk) begin
            if (preset) begin
                // Reset: timers stopped and preset, flags cleared (p.3-1).
                cnt[i]   <= wr_lat[i] ? new_latch : latch[i];
                flag[i]  <= 1'b0;
                armed[i] <= 1'b0;
                outq[i]  <= 1'b0;
                fired[i] <= 1'b0;
                ce[i]    <= 1'b0;
                tos[i]   <= 1'b0;
            end else begin
                // ---- the counter ----
                if (init) begin
                    cnt[i]   <= wr_lat[i] ? new_latch : latch[i];
                    outq[i]  <= 1'b0;
                    fired[i] <= 1'b0;
                    tos[i]   <= 1'b0;
                end else if (tick[i]) begin
                    if (to) begin
                        cnt[i] <= latch[i];
                        tos[i] <= 1'b1;
                    end else if (dual && lo_zero) begin
                        cnt[i] <= {cnt[i][15:8] - 8'd1, latch[i][7:0]};
                    end else if (dual) begin
                        cnt[i][7:0] <= cnt[i][7:0] - 8'd1;
                    end else begin
                        cnt[i] <= cnt[i] - 16'd1;
                    end
                    // ---- the output (p.1-1, p.3-5..3-9) ----
                    if (meas || (!ss && !dual)) begin
                        // low for the first time out, then a change of
                        // state at each one
                        if (to) outq[i] <= !outq[i];
                    end else if (dual) begin
                        // high for the low byte's count before each time
                        // out; once only per initialisation in single shot
                        if (to) begin
                            outq[i] <= 1'b0;
                            if (ss) fired[i] <= 1'b1;
                        end else if (hi_zero && !lo_zero && !(ss && fired[i])) begin
                            outq[i] <= 1'b1;
                        end
                    end else begin
                        // single shot, 16 bit: low for one count, high
                        // until the time out, then low until the next
                        // initialisation
                        if (to) begin
                            outq[i]  <= 1'b0;
                            fired[i] <= 1'b1;
                        end else if (!fired[i]) begin
                            outq[i] <= 1'b1;
                        end
                    end
                end

                // ---- the counter-enable flip-flop (comparison modes) ----
                // set by a falling gate with no latch write and no flag;
                // reset by a latch write, a flag, and in pulse width mode
                // by the gate going high (p.3-8, p.3-9).
                if (wr_lat[i] || flag[i] || flag_set[i] || (pw && g_n[i]))
                    ce[i] <= 1'b0;
                else if (meas && g_fall[i])
                    ce[i] <= 1'b1;

                // ---- the interrupt flag (p.3-2, p.3-10) ----
                // Cleared by initialisation, or by a read of status that
                // saw it set followed by a read of this timer's counter.
                // A flag set on the clock of the clearing access stays set.
                if (flag_set[i]) begin
                    flag[i] <= 1'b1;
                end else if (init || (rd_cnt[i] && armed[i])) begin
                    flag[i] <= 1'b0;
                end
                if (init || rd_cnt[i])
                    armed[i] <= 1'b0;
                else if (rd_sr)
                    armed[i] <= flag[i];
            end
        end

        assign o[i] = c[7] && outq[i];       // CRx7 = 0: held low (p.3-4)
        // bit 6 is the interrupt enable, used by the status logic below;
        // bit 0 is CR1's reset, CR2's register select and CR3's prescaler
        wire unused_c = c[6] ^ c[0];
    end

    always_ff @(posedge clk)
        if (preset || init_v[2])
            presc <= 3'd0;
        else if (clk_ev_v[2] && en_v[2] && cr[2][0])
            presc <= presc + 3'd1;

    // ---- the LSB buffer (p.3-3) ------------------------------------------

    always_ff @(posedge clk) begin
        if (rst)
            lsb_buf <= 8'h00;
        else if (rd_cnt[0]) lsb_buf <= cnt[0][7:0];
        else if (rd_cnt[1]) lsb_buf <= cnt[1][7:0];
        else if (rd_cnt[2]) lsb_buf <= cnt[2][7:0];
    end

    // ---- status and the composite interrupt (p.3-10) ---------------------

    wire irq = |(flag & {cr[2][6], cr[1][6], cr[0][6]});
    wire [7:0] sr = {irq, 4'b0000, flag};

    always_comb begin
        case (rs)
            3'd1:          dout = sr;
            3'd2:          dout = cnt[0][15:8];
            3'd4:          dout = cnt[1][15:8];
            3'd6:          dout = cnt[2][15:8];
            3'd3, 3'd5,
            3'd7:          dout = lsb_buf;
            default:       dout = 8'h00;    // "No Operation" (p.3-1)
        endcase
    end
    assign dout_oe  = cs && rw;
    assign irq_pull = irq;

    // the prescaler is timer 3's alone
    wire unused = ^{init_v[1:0], en_v[1:0], clk_ev_v[1:0]};
endmodule

`default_nettype wire
