// mc6850.sv - Motorola MC6850 ACIA, functional core.
//
// Source: the MC6850 data sheet in Motorola's 1983 8-Bit Microprocessor
// and Peripheral Data book, pages 3-494 to 3-502 (doc/mc6850.md has every
// fact with its page and the list of what no document settles).
//
// ONE CLOCK, THREE ENABLES. Nothing here is clocked by the part's own
// clocks; they arrive as one-`clk` enables, so the core runs at any FPGA
// clock faster than all three:
//
//   e_en     the falling edge of E: a selected access completes on it
//            (p.3-499 "Enable"; p.3-500 TDR "written during the negative
//            transition of the enable"). Nothing else in the part uses E.
//   txc_en   the falling edge of TX CLK: "The transmitter initiates data
//            on the negative transition of the clock" (p.3-499).
//   rxc_en   the rising edge of RX CLK: "The receiver samples the data on
//            the positive transition of the clock" (p.3-499). DCD is
//            sampled on it too ("The Rx CLK must be running for proper
//            DCD operation", p.3-500).
//
// The bus is the part's register interface with the chip selects already
// decoded: `cs` = CS0 & CS1 & !CS2, with R/W and RS as on the pins. `dout`
// is combinational, so a host reads it before the e_en of the access; the
// access's side effects (clearing RDRF, the DCD and overrun sequences,
// TDRE) land on the e_en edge. The real E cycle is mc6850_bus.sv.
//
// `rst` is the power-on reset ("internal power-on reset logic", p.3-498):
// synchronous, active high. It leaves the part HELD in reset, RTS and IRQ
// inactive, until software applies a master reset (CR1..0 = 11) and then
// releases it, as the data sheet requires.
//
// Registers (Table 1, p.3-500): RS = 0 control (write) / status (read),
// RS = 1 transmit data (write) / receive data (read).
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module mc6850 #(
    // 1: RxD, /CTS and /DCD go through two synchronising flops here.
    // 0: the host has synchronised them, with RX CLK, already (the bus
    // layer does, so that RxD and the clock edge stay aligned in the
    // divide-by-one mode; a C host is synchronous and needs none).
    parameter bit SYNC_INPUTS = 1
) (
    input  var logic       clk,
    input  var logic       rst,      // power-on reset, synchronous, active high
    input  var logic       e_en,     // one clk: falling edge of E
    input  var logic       txc_en,   // one clk: falling edge of TX CLK
    input  var logic       rxc_en,   // one clk: rising edge of RX CLK

    // processor bus, chip selects decoded
    input  var logic       cs,       // CS0 & CS1 & !CS2
    input  var logic       rw,       // 1 = read
    input  var logic       rs,       // register select
    input  var logic [7:0] din,
    output var logic [7:0] dout,
    output var logic       dout_oe,  // this chip is answering a read

    // serial and modem pins, levels as on the package
    input  var logic       rxd,
    output var logic       txd,
    input  var logic       cts_n,
    input  var logic       dcd_n,
    output var logic       rts_n,
    output var logic       irq_pull  // /IRQ, open drain: 1 = pulling low
);

    // ---- inputs ----------------------------------------------------------

    logic rxd_s, cts_s, dcd_s;
    if (SYNC_INPUTS) begin : g_sync
        rc_sync u_rxd (.clk, .rst, .tick(1'b1), .pin(rxd),
                       .level(), .now(rxd_s), .rise(), .fall());
        rc_sync u_cts (.clk, .rst, .tick(1'b1), .pin(cts_n),
                       .level(), .now(cts_s), .rise(), .fall());
        rc_sync u_dcd (.clk, .rst, .tick(1'b1), .pin(dcd_n),
                       .level(), .now(dcd_s), .rise(), .fall());
    end else begin : g_nosync
        assign rxd_s = rxd;
        assign cts_s = cts_n;
        assign dcd_s = dcd_n;
    end

    // ---- access decode ---------------------------------------------------

    wire wr_cr  = e_en && cs && !rw && !rs;
    wire wr_tdr = e_en && cs && !rw &&  rs;
    wire rd_sr  = e_en && cs &&  rw && !rs;
    wire rd_rdr = e_en && cs &&  rw &&  rs;

    // ---- control register and the reset states (p.3-498, p.3-501) -------
    //
    // CR1..0 = 11 is master reset, and the part stays reset for as long as
    // they hold it. The control register is written whole: "Master reset
    // does not affect other Control Register bits", and CR5/CR6 written
    // with it set RTS (p.3-498). The power-on reset is released only by
    // a master reset; during that first master reset RTS and IRQ are
    // still held high (p.3-498).

    logic [7:0] cr;
    logic       por, por_mr;

    always_ff @(posedge clk) begin
        if (rst) begin
            cr     <= 8'h00;
            por    <= 1'b1;
            por_mr <= 1'b0;
        end else if (wr_cr) begin
            cr <= din;
            if (din[1:0] == 2'b11)
                por_mr <= 1'b1;
            else if (por_mr)
                por <= 1'b0;
        end
    end

    wire in_reset = por || cr[1:0] == 2'b11;

    // Word select (CR4..2, p.3-501): seven data bits always carry parity.
    wire       w8      = cr[4];
    wire       par_en  = !cr[4] || cr[3];
    wire       par_odd = cr[2];
    wire       stop2   = !cr[3] && !(cr[4] && cr[2]);   // 000, 001, 100
    // Counter divide (CR1..0): /1, /16, /64.
    wire       div1    = cr[1:0] == 2'b00;
    wire [5:0] div_top = cr[1:0] == 2'b01 ? 6'd15 : 6'd63;   // N - 1
    wire [5:0] div_mid = cr[1:0] == 2'b01 ? 6'd7  : 6'd31;   // N/2 - 1

    // ---- modem inputs ----------------------------------------------------
    //
    // DCD is sampled on RX CLK. A low-to-high transition latches the DCD
    // status bit, which then stays high after the input returns low until
    // a read of status (seeing it) followed by a read of data (p.3-501).

    logic dcd_q, dcd_lat, dcd_arm;
    wire  dcd_rise = rxc_en && dcd_s && !dcd_q;

    always_ff @(posedge clk) begin
        if (rst)
            dcd_q <= 1'b0;
        else if (rxc_en)
            dcd_q <= dcd_s;
        if (rst || in_reset) begin
            dcd_lat <= 1'b0;
            dcd_arm <= 1'b0;
        end else begin
            if (rd_rdr && dcd_arm) begin
                dcd_lat <= 1'b0;
                dcd_arm <= 1'b0;
            end else if (rd_sr && dcd_lat) begin
                dcd_arm <= 1'b1;
            end
            if (dcd_rise)
                dcd_lat <= 1'b1;
        end
    end

    // ---- transmitter (p.3-498 TRANSMIT, p.3-500 TDR) ---------------------
    //
    // A free-running divider makes bit times from TX CLK. An idle
    // transmitter looks for a character at each bit boundary ("within
    // 1-bit time of the trailing edge of the Write command"); the transfer
    // to the shift register begins the start bit and empties TDR. A
    // character waiting when the last stop bit ends starts at once.

    typedef enum logic [2:0] {T_IDLE, T_START, T_DATA, T_PAR, T_STOP} tstate_t;
    tstate_t    tst;
    logic [5:0] tx_div;
    logic [7:0] tdr, tx_sr;
    logic       tdr_full;
    logic [2:0] tx_bit;
    logic       tx_stop, tx_line;

    wire tx_bit_en = txc_en && (div1 || tx_div == div_top);
    wire [2:0] last_bit = w8 ? 3'd7 : 3'd6;
    wire [7:0] tx_sr_m = w8 ? tx_sr : {1'b0, tx_sr[6:0]};
    wire tx_par = par_odd ? ~^tx_sr_m : ^tx_sr_m;
    wire tx_load = tx_bit_en && tdr_full &&
                   (tst == T_IDLE || (tst == T_STOP && (tx_stop || !stop2)));

    always_ff @(posedge clk) begin
        if (rst || in_reset) begin
            tst      <= T_IDLE;
            tx_div   <= 6'd0;
            tdr_full <= 1'b0;
            tx_bit   <= 3'd0;
            tx_stop  <= 1'b0;
            tx_line  <= 1'b1;
        end else begin
            if (txc_en)
                tx_div <= (div1 || tx_div == div_top) ? 6'd0 : tx_div + 6'd1;
            if (tx_load) begin
                tx_sr    <= tdr;
                tdr_full <= 1'b0;
            end
            if (wr_tdr)
                tdr_full <= 1'b1;
            if (tx_bit_en) begin
                case (tst)
                    T_START: begin
                        tst     <= T_DATA;
                        tx_bit  <= 3'd0;
                        tx_line <= tx_sr[0];
                    end
                    T_DATA: begin
                        if (tx_bit == last_bit) begin
                            if (par_en) begin
                                tst     <= T_PAR;
                                tx_line <= tx_par;
                            end else begin
                                tst     <= T_STOP;
                                tx_stop <= 1'b0;
                                tx_line <= 1'b1;
                            end
                        end else begin
                            tx_bit  <= tx_bit + 3'd1;
                            tx_line <= tx_sr[tx_bit + 3'd1];
                        end
                    end
                    T_PAR: begin
                        tst     <= T_STOP;
                        tx_stop <= 1'b0;
                        tx_line <= 1'b1;
                    end
                    T_STOP: begin
                        if (stop2 && !tx_stop) begin
                            tx_stop <= 1'b1;
                        end else if (tx_load) begin
                            tst     <= T_START;
                            tx_line <= 1'b0;
                        end else begin
                            tst     <= T_IDLE;
                            tx_line <= 1'b1;
                        end
                    end
                    default: begin    // T_IDLE
                        if (tx_load) begin
                            tst     <= T_START;
                            tx_line <= 1'b0;
                        end else begin
                            tx_line <= 1'b1;
                        end
                    end
                endcase
            end
        end
    end

    always_ff @(posedge clk)
        if (wr_tdr && !in_reset)
            tdr <= din;

    // ---- receiver (p.3-499 RECEIVE, p.3-500) -----------------------------
    //
    // Divide by 16 or 64: 8 or 32 consecutive low samples are the start
    // bit's first half ("False start bit deletion"); a high sample before
    // then starts the count again. Each bit is then sampled 16 or 64
    // clocks on, at its middle. Divide by 1: the clock is synchronised to
    // the data externally, so every rising edge samples one bit and the
    // first low one is the start bit. The first stop bit is checked; DCD
    // high holds the receiver initialised (p.3-500).

    typedef enum logic [1:0] {R_IDLE, R_DATA, R_PAR, R_STOP} rstate_t;
    rstate_t    rxs;
    logic [5:0] rx_cnt;
    logic [2:0] rx_bit;
    logic [7:0] rx_sr;
    logic       rx_parb;

    wire rx_samp = rxc_en && (div1 || rx_cnt == div_top);
    wire rx_done = rx_samp && rxs == R_STOP;
    wire [7:0] rx_data = w8 ? rx_sr : {1'b0, rx_sr[6:0]};
    wire rx_pe = par_en && (rx_parb != (par_odd ? ~^rx_data : ^rx_data));
    wire rx_fe = !rxd_s;

    always_ff @(posedge clk) begin
        if (rst || in_reset || dcd_q) begin
            rxs    <= R_IDLE;
            rx_cnt <= 6'd0;
            rx_bit <= 3'd0;
        end else if (rxc_en) begin
            case (rxs)
                R_IDLE: begin
                    if (rxd_s) begin
                        rx_cnt <= 6'd0;
                    end else if (div1 || rx_cnt == div_mid) begin
                        rxs    <= R_DATA;
                        rx_cnt <= 6'd0;
                        rx_bit <= 3'd0;
                    end else begin
                        rx_cnt <= rx_cnt + 6'd1;
                    end
                end
                default: begin
                    rx_cnt <= rx_samp ? 6'd0 : rx_cnt + 6'd1;
                    if (rx_samp) begin
                        case (rxs)
                            R_DATA: begin
                                rx_sr[rx_bit] <= rxd_s;
                                rx_bit        <= rx_bit + 3'd1;
                                if (rx_bit == last_bit)
                                    rxs <= par_en ? R_PAR : R_STOP;
                            end
                            R_PAR: begin
                                rx_parb <= rxd_s;
                                rxs     <= R_STOP;
                            end
                            default: rxs <= R_IDLE;   // R_STOP
                        endcase
                    end
                end
            endcase
        end
    end

    // ---- receive data register and its status (p.3-500, p.3-501) ---------
    //
    // A finished character goes to RDR only if RDR is empty; FE and PE go
    // with it and stay as long as it does. One arriving while RDR is full
    // is lost, and the overrun shows in the status only once the valid
    // character before it has been read: that read leaves RDRF set, and
    // the next read of data clears both (p.3-501, p.3-502).

    logic [7:0] rdr;
    logic       rdrf, fe, pe, ovr_pend, ovr;

    logic rdrf_after;   // RDRF once this clock's read of data has acted
    always_comb begin
        rdrf_after = rdrf;
        if (rd_rdr && !ovr_pend)
            rdrf_after = 1'b0;
    end

    always_ff @(posedge clk) begin
        if (rst || in_reset) begin
            rdrf     <= 1'b0;
            fe       <= 1'b0;
            pe       <= 1'b0;
            ovr_pend <= 1'b0;
            ovr      <= 1'b0;
        end else begin
            if (rd_rdr) begin
                if (ovr) begin
                    ovr  <= 1'b0;
                    rdrf <= 1'b0;
                end else if (ovr_pend) begin
                    ovr      <= 1'b1;
                    ovr_pend <= 1'b0;
                end else begin
                    rdrf <= 1'b0;
                end
            end
            if (rx_done) begin
                if (rdrf_after) begin
                    ovr_pend <= 1'b1;
                end else begin
                    rdr  <= rx_data;
                    rdrf <= 1'b1;
                    fe   <= rx_fe;
                    pe   <= rx_pe;
                end
            end
        end
    end

    // ---- status and interrupts (p.3-499, p.3-501, p.3-502) ---------------
    //
    // Overrun is listed as a receive interrupt source; while it is shown
    // RDRF stays set (p.3-502), so RDRF already carries the interrupt and
    // the `ovr` term below never decides it. It is kept as the data
    // sheet's list.

    wire rdrf_s = rdrf && !dcd_q;               // DCD high: RDRF reads empty
    wire tdre_s = !tdr_full && !cts_s && !in_reset;
    wire tx_irq = cr[6:5] == 2'b01 && tdre_s;
    wire rx_irq = cr[7] && (rdrf_s || ovr || dcd_lat);
    wire irq    = !in_reset && (tx_irq || rx_irq);

    wire [7:0] sr = {irq, pe, ovr, fe, cts_s, dcd_lat || dcd_q, tdre_s, rdrf_s};

    assign dout    = rs ? rdr : sr;
    assign dout_oe = cs && rw;

    // ---- pins ------------------------------------------------------------
    //
    // CR6..5 (p.3-501): 00, 01 RTS low; 10 RTS high; 11 RTS low and a
    // break (space) on Tx Data.

    assign rts_n    = por || cr[6:5] == 2'b10;
    assign txd      = tx_line && !(!por && cr[6:5] == 2'b11);
    assign irq_pull = irq;
endmodule

`default_nettype wire
