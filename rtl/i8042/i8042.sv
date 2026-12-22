// i8042.sv - the 8042 PC keyboard controller: an Intel UPI-41/42
// running IBM's keyboard-controller firmware, as a behavioural core.
//
// The firmware is a mask ROM nobody may copy, so this is NOT an 8048
// family CPU: it is the behaviour the documents describe, built as
// hardware. Sources (doc/i8042.md has page numbers for each):
//   * IBM PS/2 Hardware Interface Technical Reference, Common
//     Interfaces, "Keyboard/Auxiliary Device Controller" (1990/91):
//     the Type 1 controller with an auxiliary (mouse) port, its status
//     bits, command byte, commands and translation table. THIS IS THE
//     LAYOUT MODELLED.
//   * IBM PC AT Technical Reference (1986), System Board, "Keyboard
//     Controller": the timeouts, the inhibit switch, AA/AB, the error
//     rules for a transmission, and a second translation table.
//   * Intel UPI-41A User's Manual (1980): the host interface hardware
//     (DBBIN, DBBOUT, OBF, IBF, F1 = A0 of the last write).
//   * Winbond W83C42 data sheet (1994): an 8042-compatible part with the
//     firmware built in; pinout, which port bit is on which pin.
//
// CLOCKS. One clock, `clk`. `tick` is the controller's instruction
// cycle -- the crystal divided by 15 (UPI-41A p. 2-8: a divide-by-3
// state counter and a divide-by-5 cycle counter), 1.25 us at 12 MHz --
// and everything the firmware does happens on a tick: one action per
// tick, lines sampled once per tick. The host interface is HARDWARE on
// the real part and is here too: a host access acts on the clock on
// which `cs` is high with `rd` or `wr`, whether or not it is a tick.
// Every time parameter is in ticks; the defaults are the documents'
// figures at 1.25 us a tick.
//
// HOST INTERFACE (UPI-41A pp. 2-14, 2-15). A0 = 0 is the data port (60h
// on a PC), A0 = 1 the status/command port (64h). A write latches the
// byte into the input buffer, sets IBF and copies A0 into F1 (status
// bit 3, "command/data"). A read of A0 = 0 returns the output buffer and
// clears OBF; a read of A0 = 1 returns the status register. `dout` is
// combinational on `a0`, so a host reads it before the clock on which
// the read's side effect lands.
//
// STATUS (PS/2 p. 6):  7 parity error   6 time-out   5 aux data
//                      4 inhibit (1 = not inhibited)  3 F1 command/data
//                      2 system flag    1 IBF        0 OBF
//
// COMMAND BYTE (controller RAM address 0; PS/2 p. 10, AT p. 1-51):
//   6 translate   5 aux disabled   4 keyboard disabled
//   3 inhibit override (AT; reserved on PS/2)   2 system flag
//   1 IRQ12 enable   0 IRQ1 enable
//
// OUTPUT PORT (PS/2 p. 9): 7 kbd data  6 kbd clock  5 IRQ12  4 IRQ1
//   3 aux clock  2 aux data  1 gate A20  0 /reset (0 resets the CPU).
// INPUT PORT: 7..2 the board's straps (AT p. 1-55: 7 is the keyboard
//   inhibit switch), 1 aux data in, 0 kbd data in (PS/2 p. 8).
//
// The PS/2 links are i8042_ps2. Lines are reported as `*_pull` (1 =
// this chip pulls the open-collector line low); the board owns the
// wired-AND and the pull-ups.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module i8042 #(
    parameter int RX_TIMEOUT       = 1600,   // 2 ms   (AT p. 1-43)
    parameter int TX_START_TIMEOUT = 12000,  // 15 ms  (AT p. 1-48)
    parameter int TX_DONE_TIMEOUT  = 1600,   // 2 ms   (AT p. 1-48)
    parameter int RESP_TIMEOUT     = 20000,  // 25 ms  (AT p. 1-48)
    parameter int RTS_TICKS        = 80,     // 100 us, UNVERIFIED
    parameter int PULSE_TICKS      = 5,      // ~6 us  (AT p. 1-54)
    parameter int TEST_TICKS       = 8       // per interface-test step, UNVERIFIED
) (
    input  var logic       clk,
    input  var logic       rst,        // synchronous, active high
    input  var logic       tick,       // one clk per instruction cycle

    // host
    input  var logic       cs,
    input  var logic       rd,         // with cs: a read completes on this clock
    input  var logic       wr,         // with cs: a write completes on this clock
    input  var logic       a0,
    input  var logic [7:0] din,
    output var logic [7:0] dout,
    output var logic       dout_oe,

    // keyboard link
    input  var logic       kbd_clk_in,
    input  var logic       kbd_dat_in,
    output var logic       kbd_clk_pull,
    output var logic       kbd_dat_pull,
    // auxiliary device link
    input  var logic       aux_clk_in,
    input  var logic       aux_dat_in,
    output var logic       aux_clk_pull,
    output var logic       aux_dat_pull,

    input  var logic [7:2] p1_in,      // input port straps; 7 = inhibit switch

    output var logic       irq1,
    output var logic       irq12,
    output var logic       a20,        // 1 = address line 20 enabled
    output var logic       rc_n        // 0 = reset the processor
);
    // ---- the two links --------------------------------------------------

    logic       en_k, en_a, txreq_k, txreq_a;
    logic [7:0] tx_d;
    logic       k_clk_pull, k_dat_pull, a_clk_pull, a_dat_pull;
    logic       k_clk_lvl, k_dat_lvl, a_clk_lvl, a_dat_lvl;
    logic       k_rxv, k_perr, k_tmo, k_txok, k_txerr, k_busy;
    logic       a_rxv, a_perr, a_tmo, a_txok, a_txerr, a_busy;
    logic [7:0] k_rx, a_rx;

    i8042_ps2 #(.RX_TIMEOUT(RX_TIMEOUT), .TX_START_TIMEOUT(TX_START_TIMEOUT),
                .TX_DONE_TIMEOUT(TX_DONE_TIMEOUT), .RTS_TICKS(RTS_TICKS)) u_kbd (
        .clk, .rst, .tick, .clk_in(kbd_clk_in), .dat_in(kbd_dat_in),
        .clk_pull(k_clk_pull), .dat_pull(k_dat_pull),
        .clk_lvl(k_clk_lvl), .dat_lvl(k_dat_lvl),
        .en(en_k), .tx_req(txreq_k), .tx_byte(tx_d),
        .rx_valid(k_rxv), .rx_byte(k_rx), .rx_perr(k_perr), .rx_tmo(k_tmo),
        .tx_ok(k_txok), .tx_err(k_txerr), .busy(k_busy));

    i8042_ps2 #(.RX_TIMEOUT(RX_TIMEOUT), .TX_START_TIMEOUT(TX_START_TIMEOUT),
                .TX_DONE_TIMEOUT(TX_DONE_TIMEOUT), .RTS_TICKS(RTS_TICKS)) u_aux (
        .clk, .rst, .tick, .clk_in(aux_clk_in), .dat_in(aux_dat_in),
        .clk_pull(a_clk_pull), .dat_pull(a_dat_pull),
        .clk_lvl(a_clk_lvl), .dat_lvl(a_dat_lvl),
        .en(en_a), .tx_req(txreq_a), .tx_byte(tx_d),
        .rx_valid(a_rxv), .rx_byte(a_rx), .rx_perr(a_perr), .rx_tmo(a_tmo),
        .tx_ok(a_txok), .tx_err(a_txerr), .busy(a_busy));

    // ---- state ----------------------------------------------------------

    logic [7:0] ibuf, obuf;
    logic       ibf, obf, f1;
    logic       st_perr, st_to, st_aux, st_inh;
    logic [7:0] ram [32];          // controller RAM; address 0 = command byte
    // bit 7 is reserved: stored and read back, used for nothing
    /* verilator lint_off UNUSEDSIGNAL */
    wire  [7:0] ccb = ram[0];
    /* verilator lint_on UNUSEDSIGNAL */

    logic       op_rc, op_a20;     // output port bits 0 and 1 as written
    logic [3:0] pulse;             // output port bits being pulsed low
    logic [2:0] pulse_t;

    // the byte waiting for the output buffer
    logic       pend_v, pend_aux, pend_upd, pend_perr, pend_to;
    logic [7:0] pend_d;

    // a byte received from each link, not yet handled
    logic       kh_v, kh_perr, kh_tmo, kh_resp;
    logic [7:0] kh;
    logic       ah_v, ah_perr, ah_tmo;
    logic [7:0] ah;

    logic       f0_seen;           // translate: a break prefix came in

    // what the next data byte (A0 = 0) is for
    typedef enum logic [2:0] {
        E_NONE, E_RAM, E_OP, E_OBK, E_OBA, E_AUX, E_PW
    } expect_t;
    expect_t    expect_d;
    logic [4:0] exp_addr;

    typedef enum logic [2:0] {
        F_IDLE, F_TXREQ, F_TXWAIT, F_RESP, F_NOTX, F_TEST
    } fsm_t;
    fsm_t        fsm;
    logic        ch;               // the link a send or test is on: 1 = aux
    logic [14:0] tmr;
    logic [1:0]  tstep;
    logic        t_clk, t_dat;     // interface test: lines pulled

    // password (PS/2 pp. 2-3)
    logic [7:0] pw [7];
    logic [2:0] pw_len, pw_idx;
    logic       secure;

    // ---- translation ------------------------------------------------------

    logic [7:0] kx;
    i8042_xlat u_xlat (.i(kh), .o(kx), .known());

    wire kinh = !p1_in[7] && !ccb[3];              // AT p. 1-48
    // what a keyboard byte becomes (translate on: set 1, break prefix
    // folded in as bit 7 -- PS/2 p. 4, its examples; the text says AND)
    wire [7:0] kbyte = ccb[6] ? (kx | {f0_seen, 7'd0}) : kh;

    // ---- link enables -------------------------------------------------------
    //
    // A link may send only while the controller has room for what it sends:
    // nothing in the output buffer or waiting for it, nothing held from
    // that link, the link not disabled in the command byte, and the
    // controller not busy with a send or a test. After a send the link it
    // went to is released to answer whatever the output buffer holds.

    wire idle_room = fsm == F_IDLE && !pend_v && !obf;
    wire resp_k    = fsm == F_RESP && !ch;
    wire resp_a    = fsm == F_RESP &&  ch;
    assign en_k = !ccb[4] && !kh_v && (idle_room || resp_k);
    assign en_a = !ccb[5] && !ah_v && (idle_room || resp_a);
    assign txreq_k = tick && fsm == F_TXREQ && !ch && !k_busy;
    assign txreq_a = tick && fsm == F_TXREQ &&  ch && !a_busy;

    wire [7:0] outport = {!kbd_dat_pull, !kbd_clk_pull, irq12, irq1,
                          !aux_clk_pull, !aux_dat_pull, a20, rc_n};
    wire [7:0] inport  = {p1_in[7:2], a_dat_lvl, k_dat_lvl};

    // ---- the firmware ----------------------------------------------------------

    always_ff @(posedge clk) begin
        if (rst) begin
            ibuf <= '0; obuf <= '0;
            ibf <= 1'b0; obf <= 1'b0; f1 <= 1'b0;
            st_perr <= 1'b0; st_to <= 1'b0; st_aux <= 1'b0; st_inh <= 1'b1;
            for (int i = 0; i < 32; i++) ram[i] <= '0;
            op_rc <= 1'b1; op_a20 <= 1'b1;      // PS/2 p. 9: A20 on at power-on
            pulse <= '0; pulse_t <= '0;
            pend_v <= 1'b0; pend_aux <= 1'b0; pend_upd <= 1'b0;
            pend_perr <= 1'b0; pend_to <= 1'b0; pend_d <= '0;
            kh_v <= 1'b0; kh_perr <= 1'b0; kh_tmo <= 1'b0; kh_resp <= 1'b0; kh <= '0;
            ah_v <= 1'b0; ah_perr <= 1'b0; ah_tmo <= 1'b0; ah <= '0;
            f0_seen <= 1'b0;
            expect_d <= E_NONE; exp_addr <= '0;
            fsm <= F_IDLE; ch <= 1'b0; tmr <= '0; tstep <= '0; tx_d <= '0;
            t_clk <= 1'b0; t_dat <= 1'b0;
            for (int i = 0; i < 7; i++) pw[i] <= '0;
            pw_len <= '0; pw_idx <= '0; secure <= 1'b0;
        end else begin
            // ---- host reads (hardware) ----
            if (cs && rd && !a0) obf <= 1'b0;

            // ---- bytes arriving from the links ----
            if (tick && (k_rxv || k_tmo)) begin
                kh_v <= 1'b1; kh <= k_rx; kh_perr <= k_rxv && k_perr;
                kh_tmo <= k_tmo; kh_resp <= 1'b0;
            end
            if (tick && (a_rxv || a_tmo)) begin
                ah_v <= 1'b1; ah <= a_rx; ah_perr <= a_rxv && a_perr;
                ah_tmo <= a_tmo;
            end

            if (tick) begin
                // ---- output port pulses ----
                if (pulse_t != 0) pulse_t <= pulse_t - 3'd1;
                else pulse <= '0;

                // ---- the output buffer takes the waiting byte ----
                if (pend_v && !obf) begin
                    obuf   <= pend_d;
                    obf    <= 1'b1;
                    st_aux <= pend_aux;
                    st_inh <= p1_in[7];             // AT p. 1-50, bit 4
                    if (pend_upd) begin
                        st_perr <= pend_perr;
                        st_to   <= pend_to;
                    end
                    pend_v <= 1'b0;
                end

                unique case (fsm)
                F_IDLE: if (!pend_v) begin
                    if (ibf && !secure) begin
                        ibf <= 1'b0;
                        if (f1) begin
                            // ---- a command (A0 = 1) ----
                            expect_d <= E_NONE;
                            casez (ibuf)
                                8'b001?_????: begin          // 20-3F read RAM
                                    pend_v <= 1'b1; pend_d <= ram[ibuf[4:0]];
                                    pend_aux <= 1'b0; pend_upd <= 1'b0;
                                end
                                8'b011?_????: begin          // 60-7F write RAM
                                    expect_d <= E_RAM; exp_addr <= ibuf[4:0];
                                end
                                8'hA4: begin
                                    pend_v <= 1'b1; pend_aux <= 1'b0; pend_upd <= 1'b0;
                                    pend_d <= (pw_len != 0) ? 8'hFA : 8'hF1;
                                end
                                8'hA5: begin expect_d <= E_PW; pw_len <= '0; end
                                8'hA6: if (pw_len != 0) begin
                                    secure <= 1'b1; pw_idx <= '0;
                                    if (ram[5'h13] != 0) begin
                                        pend_v <= 1'b1; pend_d <= ram[5'h13];
                                        pend_aux <= 1'b0; pend_upd <= 1'b0;
                                    end
                                end
                                8'hA7: ram[0][5] <= 1'b1;
                                8'hA8: ram[0][5] <= 1'b0;
                                8'hA9, 8'hAB: begin
                                    fsm <= F_TEST; ch <= ibuf == 8'hA9;
                                    tstep <= '0; tmr <= '0;
                                    t_clk <= 1'b0; t_dat <= 1'b0;
                                end
                                8'hAA: begin
                                    pend_v <= 1'b1; pend_d <= 8'h55;
                                    pend_aux <= 1'b0; pend_upd <= 1'b0;
                                    ram[0][2] <= 1'b1;       // AT p. 1-50, bit 2
                                end
                                8'hAD: ram[0][4] <= 1'b1;
                                8'hAE: ram[0][4] <= 1'b0;
                                8'hC0: begin
                                    pend_v <= 1'b1; pend_d <= inport;
                                    pend_aux <= 1'b0; pend_upd <= 1'b0;
                                end
                                8'hC2: {st_perr, st_to, st_aux, st_inh} <= inport[7:4];
                                8'hC3: {st_perr, st_to, st_aux, st_inh} <= inport[3:0];
                                8'hD0: begin
                                    pend_v <= 1'b1; pend_d <= outport;
                                    pend_aux <= 1'b0; pend_upd <= 1'b0;
                                end
                                8'hD1: expect_d <= E_OP;
                                8'hD2: expect_d <= E_OBK;
                                8'hD3: expect_d <= E_OBA;
                                8'hD4: expect_d <= E_AUX;
                                8'hE0: begin                 // Type 1: zeroes (PS/2 p. 13)
                                    pend_v <= 1'b1; pend_d <= 8'h00;
                                    pend_aux <= 1'b0; pend_upd <= 1'b0;
                                end
                                8'b1111_????: begin          // F0-FF pulse
                                    pulse   <= ~ibuf[3:0];
                                    pulse_t <= 3'(PULSE_TICKS - 1);
                                end
                                default: ;                   // UNVERIFIED: ignored
                            endcase
                        end else begin
                            // ---- a data byte (A0 = 0) ----
                            expect_d <= E_NONE;
                            unique case (expect_d)
                                E_RAM: ram[exp_addr] <= ibuf;
                                E_OP: begin
                                    op_rc  <= ibuf[0];
                                    op_a20 <= ibuf[1];
                                end
                                E_OBK, E_OBA: begin
                                    pend_v <= 1'b1; pend_d <= ibuf;
                                    pend_aux <= expect_d == E_OBA; pend_upd <= 1'b0;
                                end
                                E_PW: if (ibuf != 0) begin
                                    expect_d <= E_PW;
                                    if (pw_len != 3'd7) begin
                                        pw[pw_len] <= ibuf;
                                        pw_len <= pw_len + 3'd1;
                                    end
                                end
                                E_AUX, E_NONE: begin
                                    ch   <= expect_d == E_AUX;
                                    tx_d <= ibuf;
                                    tmr  <= '0;
                                    fsm  <= (expect_d == E_AUX ? ccb[5] : ccb[4])
                                            ? F_NOTX : F_TXREQ;
                                end
                                default: ;
                            endcase
                        end
                    end else if (kh_v && !obf) begin
                        // ---- a keyboard byte ----
                        kh_v <= 1'b0;
                        if (kh_tmo) begin
                            pend_v <= 1'b1; pend_d <= 8'hFF; pend_aux <= 1'b0;
                            pend_upd <= 1'b1; pend_perr <= 1'b0; pend_to <= 1'b1;
                        end else if (kh_perr) begin
                            pend_v <= 1'b1; pend_d <= 8'hFF; pend_aux <= 1'b0;
                            pend_upd <= 1'b1; pend_perr <= 1'b1; pend_to <= 1'b0;
                        end else if (kinh && !kh_resp) begin
                            ;                                // AT p. 1-48: dropped
                        end else if (ccb[6] && kh == 8'hF0) begin
                            f0_seen <= 1'b1;
                        end else begin
                            f0_seen <= 1'b0;
                            if (secure) begin
                                if (kbyte == ram[5'h16] || kbyte == ram[5'h17] || kbyte[7]) begin
                                    ;                        // not compared
                                end else if (kbyte == pw[pw_idx]) begin
                                    if (pw_idx + 3'd1 == pw_len) begin
                                        secure <= 1'b0;
                                        pw_idx <= '0;
                                        if (ram[5'h14] != 0) begin
                                            pend_v <= 1'b1; pend_d <= ram[5'h14];
                                            pend_aux <= 1'b0; pend_upd <= 1'b0;
                                        end
                                    end else begin
                                        pw_idx <= pw_idx + 3'd1;
                                    end
                                end else begin
                                    pw_idx <= (kbyte == pw[0]) ? 3'd1 : 3'd0;
                                end
                            end else begin
                                pend_v <= 1'b1; pend_d <= kbyte; pend_aux <= 1'b0;
                                pend_upd <= 1'b1; pend_perr <= 1'b0; pend_to <= 1'b0;
                            end
                        end
                    end else if (ah_v && !obf) begin
                        // ---- an auxiliary device byte ----
                        ah_v <= 1'b0;
                        if (!secure) begin
                            pend_v <= 1'b1; pend_aux <= 1'b1; pend_upd <= 1'b1;
                            pend_d    <= (ah_tmo || ah_perr) ? 8'hFF : ah;
                            pend_perr <= ah_perr;
                            pend_to   <= ah_tmo;
                        end
                    end
                end
                F_TXREQ: if (ch ? !a_busy : !k_busy) fsm <= F_TXWAIT;
                F_TXWAIT: begin
                    if (ch ? a_txok : k_txok) begin
                        fsm <= F_RESP; tmr <= '0;
                    end else if (ch ? a_txerr : k_txerr) begin
                        // AT p. 1-48: not clocked out -- FE, time-out
                        fsm <= F_IDLE;
                        pend_v <= 1'b1; pend_d <= 8'hFE; pend_aux <= ch;
                        pend_upd <= 1'b1; pend_perr <= 1'b0; pend_to <= 1'b1;
                    end
                end
                F_RESP: begin
                    tmr <= tmr + 15'd1;
                    if (ch ? ah_v : kh_v) begin
                        fsm <= F_IDLE;
                        if ((ch ? ah_perr : kh_perr) || (ch ? ah_tmo : kh_tmo)) begin
                            // PS/2 p. 6: a response with a parity error --
                            // FE, time-out and parity error
                            if (ch) ah_v <= 1'b0; else kh_v <= 1'b0;
                            pend_v <= 1'b1; pend_d <= 8'hFE; pend_aux <= ch;
                            pend_upd <= 1'b1; pend_perr <= ch ? ah_perr : kh_perr;
                            pend_to <= 1'b1;
                        end else if (!ch) kh_resp <= 1'b1;
                    end else if (tmr >= 15'(RESP_TIMEOUT)) begin
                        // no response in time: FE, time-out only
                        fsm <= F_IDLE;
                        pend_v <= 1'b1; pend_d <= 8'hFE; pend_aux <= ch;
                        pend_upd <= 1'b1; pend_perr <= 1'b0; pend_to <= 1'b1;
                    end
                end
                F_NOTX: begin
                    // the link is disabled, so the device cannot clock the
                    // byte: the transmit time-out runs out (UNVERIFIED that
                    // the firmware waits it out rather than failing at once)
                    tmr <= tmr + 15'd1;
                    if (tmr >= 15'(TX_START_TIMEOUT)) begin
                        fsm <= F_IDLE;
                        pend_v <= 1'b1; pend_d <= 8'hFE; pend_aux <= ch;
                        pend_upd <= 1'b1; pend_perr <= 1'b0; pend_to <= 1'b1;
                    end
                end
                F_TEST: begin
                    // AB/A9 (AT p. 1-52, PS/2 p. 12): release both lines and
                    // look for one stuck low, then pull each and look for it
                    // stuck high. Step order UNVERIFIED.
                    tmr <= tmr + 15'd1;
                    if (tmr >= 15'(TEST_TICKS)) begin
                        tmr <= '0;
                        tstep <= tstep + 2'd1;
                        unique case (tstep)
                            2'd0: if (!(ch ? a_clk_lvl : k_clk_lvl)) begin
                                      fsm <= F_IDLE; pend_d <= 8'h01; pend_v <= 1'b1;
                                  end else t_clk <= 1'b1;
                            2'd1: begin
                                      t_clk <= 1'b0;
                                      if (ch ? a_clk_lvl : k_clk_lvl) begin
                                          fsm <= F_IDLE; pend_d <= 8'h02; pend_v <= 1'b1;
                                      end
                                  end
                            2'd2: if (!(ch ? a_dat_lvl : k_dat_lvl)) begin
                                      fsm <= F_IDLE; pend_d <= 8'h03; pend_v <= 1'b1;
                                  end else t_dat <= 1'b1;
                            2'd3: begin
                                      t_dat <= 1'b0;
                                      fsm <= F_IDLE; pend_v <= 1'b1;
                                      pend_d <= (ch ? a_dat_lvl : k_dat_lvl) ? 8'h04 : 8'h00;
                                  end
                        endcase
                        pend_aux <= 1'b0; pend_upd <= 1'b0;
                    end
                end
                default: fsm <= F_IDLE;
                endcase
            end

            // ---- host writes (hardware); after the firmware so a byte
            // written on the clock the firmware takes the last one stays ----
            if (cs && wr) begin
                ibuf <= din;
                ibf  <= 1'b1;
                f1   <= a0;
            end
        end
    end

    // ---- outputs ------------------------------------------------------------

    wire test_k = fsm == F_TEST && !ch;
    wire test_a = fsm == F_TEST &&  ch;
    assign kbd_clk_pull = test_k ? t_clk : k_clk_pull;
    assign kbd_dat_pull = test_k ? t_dat : k_dat_pull;
    assign aux_clk_pull = (test_a ? t_clk : a_clk_pull) | pulse[3];
    assign aux_dat_pull = (test_a ? t_dat : a_dat_pull) | pulse[2];

    assign rc_n  = op_rc  && !pulse[0];
    assign a20   = op_a20 && !pulse[1];
    assign irq1  = obf && !st_aux && ccb[0];
    assign irq12 = obf &&  st_aux && ccb[1];

    wire [7:0] status = {st_perr, st_to, st_aux, st_inh && !secure,
                         f1, ccb[2], ibf, obf};
    assign dout    = a0 ? status : obuf;
    assign dout_oe = cs && rd;
endmodule

`default_nettype wire
