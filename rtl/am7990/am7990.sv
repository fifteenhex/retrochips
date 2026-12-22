// am7990.sv - AMD Am7990 LANCE, Local Area Network Controller for
// Ethernet: the register file, the initialization block, the descriptor
// rings, the DMA engine and the FIFOs, around am7990_tx and am7990_rx.
//
// Source: Am7990 LANCE Technical Manual (AMD 1986) and the Am79C90
// C-LANCE data sheet's appendix B, which lists what the Am7990 does
// differently. doc/am7990.md has every fact with its page and the list
// of what is modelled without a document.
//
// One clock. `tick` is the LANCE's own clock, TCLK (10 MHz, one bit
// time): the serial side, the 1.6 ms ring poll and every timer count it.
// The register port and the memory port act on clocks, at any rate.
//
// REGISTER PORT. `reg_stb` is one access, on the clock it is high, to
// RAP (`reg_adr` = 1, the ADR pin) or RDP; `reg_read` is the READ pin
// (1 = the chip drives data). `reg_dout` is what a read returns now and
// `reg_dout_oe` is `reg_cs && reg_read`. The DAS/READY cycle is
// am7990_bus's.
//
// MEMORY PORT (bus master). A held request: `mem_req` stays high, with
// `mem_wr`, `mem_addr` (24-bit byte address; bit 0 is what the chip puts
// on DAL00) and `mem_be` (the DAL lanes: bit 0 = DAL7..0, bit 1 =
// DAL15..8, the BM0/BM1 pins inverted) steady, until the board answers
// `mem_done` (one clock; `mem_rdata` valid on it) or `mem_err` (one
// clock; the chip sets MERR and turns the transmitter and receiver
// off). Data is as it is on DAL15..0. `mem_hold` is high from the first
// request of a burst to the end of its last, so that a bus layer keeps
// HOLD through it. The 25.6 us READY time-out that sets MERR on the real
// part belongs to the bus cycle, so it is am7990_bus's (or the board's,
// reported as `mem_err`).
//
// SIA side: TX/TENA out, RX sampled on `rclk_en` (one rising RCLK),
// RENA and CLSN as synchronous levels. NRZ data: the Manchester code is
// the Am7992's.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module am7990 (
    input  var logic        clk,
    input  var logic        rst,        // RESET pin, synchronous
    input  var logic        tick,       // TCLK: one bit time
    input  var logic [15:0] seed,       // backoff generator value at reset

    // register port
    input  var logic        reg_cs,
    input  var logic        reg_stb,
    input  var logic        reg_adr,
    input  var logic        reg_read,
    input  var logic [15:0] reg_din,
    output var logic [15:0] reg_dout,
    output var logic        reg_dout_oe,
    output var logic        intr_pull,  // 1 = pulling /INTR low (open drain)
    output var logic        csr3_bswp,
    output var logic        csr3_acon,
    output var logic        csr3_bcon,

    // memory port
    output var logic        mem_req,
    output var logic        mem_wr,
    output var logic [23:0] mem_addr,
    output var logic [1:0]  mem_be,
    output var logic [15:0] mem_wdata,
    output var logic        mem_hold,
    input  var logic [15:0] mem_rdata,
    input  var logic        mem_done,
    input  var logic        mem_err,

    // serial side (to the Am7992 SIA)
    output var logic        tx,
    output var logic        tena,
    input  var logic        rx,
    input  var logic        rclk_en,
    input  var logic        rena,
    input  var logic        clsn
);
    // ---------------------------------------------------------------
    // registers
    // ---------------------------------------------------------------
    logic        babl, cerr, miss, merr, rint, tint, idon;
    logic        inea, rxon, txon, tdmd, stop, strt, init;
    logic [1:0]  rap;
    logic [23:1] iadr;
    logic        bswp, acon, bcon;
    // initialization block
    logic        m_prom, m_intl, m_drty, m_coll, m_dtcr, m_loop, m_dtx, m_drx;
    logic [47:0] padr;
    logic [63:0] ladrf;
    logic [23:3] rdra, tdra;
    logic [2:0]  rlen, tlen;

    logic        err_s, intr_s;
    assign err_s  = babl | cerr | miss | merr;
    assign intr_s = babl | miss | merr | rint | tint | idon;

    logic [15:0] csr0;
    assign csr0 = {err_s, babl, cerr, miss, merr, rint, tint, idon,
                   intr_s, inea, rxon, txon, tdmd, stop, strt, init};

    always_comb begin
        if (reg_adr) reg_dout = {14'd0, rap};
        else case (rap)
            2'd0: reg_dout = csr0;
            2'd1: reg_dout = {iadr[15:1], 1'b0};
            2'd2: reg_dout = {8'd0, iadr[23:16]};
            default: reg_dout = {13'd0, bswp, acon, bcon};
        endcase
    end
    assign reg_dout_oe = reg_cs && reg_read;
    assign intr_pull   = intr_s && inea;
    assign csr3_bswp   = bswp;
    assign csr3_acon   = acon;
    assign csr3_bcon   = bcon;

    logic intl;
    assign intl = m_loop && m_intl;

    // ---------------------------------------------------------------
    // FIFOs. The Am7990 has one 48-byte silo; here transmit and receive
    // each have a 48-byte FIFO (doc/am7990.md, gaps).
    // ---------------------------------------------------------------
    localparam int unsigned FD = 48;

    logic [8:0] tf [FD];            // {last, byte}
    logic [5:0] tf_rp, tf_wp, tf_cnt;
    logic [7:0] rf [FD];
    logic [5:0] rf_rp, rf_wp, rf_cnt;

    function automatic logic [5:0] inc(input logic [5:0] p, input logic [5:0] n);
        logic [6:0] q;
        q = {1'b0, p} + {1'b0, n};
        inc = (q >= 7'(FD)) ? 6'(q - 7'(FD)) : q[5:0];
    endfunction

    // ---------------------------------------------------------------
    // the serial sides
    // ---------------------------------------------------------------
    logic        tx_go, tf_pop;
    logic        lb_bit, lb_on;
    logic        t_retry, t_done, t_rtry, t_lcol, t_lcar, t_uflo, t_def, t_babl, t_cerr;
    logic [3:0]  t_retries;
    logic [9:0]  t_tdr;
    logic        mac_rst;

    am7990_tx u_tx (
        .clk, .rst(mac_rst), .tick, .en(txon),
        .intl, .dtcr(m_dtcr), .drty(m_drty), .coll(m_coll), .seed,
        .go(tx_go), .fifo_empty(tf_cnt == 6'd0), .fifo_byte(tf[tf_rp][7:0]),
        .fifo_last(tf[tf_rp][8]), .fifo_pop(tf_pop),
        .rena, .clsn, .tx, .tena, .lb_bit, .lb_on,
        .retry(t_retry), .done(t_done), .st_rtry(t_rtry), .st_lcol(t_lcol),
        .st_lcar(t_lcar), .st_uflo(t_uflo), .st_def(t_def),
        .st_retries(t_retries), .st_tdr(t_tdr), .babl(t_babl), .cerr(t_cerr)
    );

    logic        r_push, r_flush, r_acc, r_rej, r_eof;
    logic [7:0]  r_byte;
    logic [11:0] r_bytes;
    logic        r_crc, r_fram, r_oflo, r_runt;
    logic        rx_drop, rx_eof_ack;

    am7990_rx u_rx (
        .clk, .rst(mac_rst), .tick, .en(rxon),
        .bit_en(intl ? tick : rclk_en), .bit_in(intl ? lb_bit : rx),
        .carrier(intl ? lb_on : rena), .clsn(intl ? 1'b0 : clsn), .tena,
        .loop(m_loop), .intl, .dtcr(m_dtcr), .prom(m_prom), .padr, .ladrf,
        .push(r_push), .push_byte(r_byte), .full(rf_cnt == 6'(FD)), .flush(r_flush),
        .acc(r_acc), .rej(r_rej), .drop(rx_drop), .eof(r_eof), .st_bytes(r_bytes),
        .st_crc(r_crc), .st_fram(r_fram), .st_oflo(r_oflo), .st_runt(r_runt),
        .eof_ack(rx_eof_ack)
    );

    // ---------------------------------------------------------------
    // controller ("microcode")
    // ---------------------------------------------------------------
    typedef enum logic [4:0] {
        S_IDLE, S_INIT,
        S_TP1, S_TP0, S_TP2, S_TSKIP, S_TLA1, S_TLA0, S_TLA2,
        S_TFILL, S_TREL, S_TST3, S_TST1,
        S_RP1, S_RP0, S_RP2, S_RLA1, S_RLA0, S_RLA2,
        S_RDMA, S_RREL, S_RBUF, S_RST3, S_RST1, S_ROFL
    } st_t;
    st_t st;

    logic        m_req, m_wr;
    logic [23:0] m_addr;
    logic [1:0]  m_be;
    logic [15:0] m_wdata;
    logic        m_hold;
    assign mem_req   = m_req;
    assign mem_wr    = m_wr;
    assign mem_addr  = m_addr;
    assign mem_be    = m_be;
    assign mem_wdata = m_wdata;
    assign mem_hold  = m_hold;

    logic        inited, init_pend, strt_pend;
    logic [3:0]  ib_i;
    logic [13:0] pcnt;
    logic        tx_poll_due, rx_poll_due, tx_poll_now, rx_poll_now;
    logic [3:0]  bn;                // transfers in this burst

    // transmit ring
    logic [6:0]  tx_idx;
    logic        tx_act, tx_all_in, tx_buff, tx_done_pend, tx_retry_pend;
    logic [23:0] t_addr;  logic [12:0] t_rem;  logic [15:0] t_tmd1;
    logic [6:0]  f_idx;   logic [23:0] f_addr; logic [12:0] f_rem; logic [15:0] f_tmd1;
    logic        tla_valid, tla_own;
    logic [23:0] tla_addr; logic [12:0] tla_rem; logic [15:0] tla_tmd1;
    logic        d_rtry, d_lcol, d_lcar, d_uflo, d_def, d_buff;
    logic [3:0]  d_retries;
    logic [9:0]  d_tdr;
    logic        intl_rej, intl_stuck;

    // receive ring
    logic [6:0]  rx_idx;
    logic        r_own, r_first, in_frame, acc_pend, rp_acc;
    logic [23:0] r_addr;  logic [12:0] r_rem;  logic [7:0] r_hadr;
    logic [6:0]  s_idx;   logic [23:0] s_addr; logic [12:0] s_rem; logic [7:0] s_hadr;
    logic        rla_valid, rla_own;
    logic [23:0] rla_addr; logic [12:0] rla_rem; logic [7:0] rla_hadr;

    logic [6:0]  tmask, rmask;
    assign tmask = 7'((8'd1 << tlen) - 8'd1);
    assign rmask = 7'((8'd1 << rlen) - 8'd1);

    function automatic logic [23:0] desc(input logic [23:3] base, input logic [6:0] idx,
                                         input logic [1:0] w);
        desc = {base, 3'b000} + {14'd0, idx, 3'b000} + {21'd0, w, 1'b0};
    endfunction
    // TMD2/RMD2 hold the buffer length negated; 0 is 4096 (Am79C90 B items 6, 18)
    function automatic logic [12:0] blen(input logic [11:0] d);
        logic [11:0] n;
        n = 12'd0 - d;
        blen = (n == 12'd0) ? 13'd4096 : {1'b0, n};
    endfunction

    logic [6:0] tx_nidx, rx_nidx;
    assign tx_nidx = (tx_idx + 7'd1) & tmask;
    assign rx_nidx = (rx_idx + 7'd1) & rmask;

    logic [5:0] tf_free;
    assign tf_free = 6'(FD) - tf_cnt;

    assign tx_go = tx_act && !tx_done_pend && !tx_retry_pend && !intl_stuck && !tf_flush &&
                   (m_loop ? tx_all_in : (tf_cnt != 6'd0));

    // which DAL lane a byte at `a` travels on (manual table 1-2)
    function automatic logic hi_lane(input logic a0, input logic sw);
        hi_lane = a0 ^ sw;
    endfunction

    // the next receive transfer: a word, a byte, or nothing yet
    logic r_word, r_bytex;
    assign r_word  = (r_rem >= 13'd2) && !r_addr[0] && (rf_cnt >= 6'd2);
    assign r_bytex = (r_rem != 13'd0) && (rf_cnt != 6'd0) &&
                     (r_addr[0] || r_rem == 13'd1 || r_eof);
    logic t_word, t_bytex;
    assign t_word  = (t_rem >= 13'd2) && !t_addr[0] && (tf_free >= 6'd2);
    assign t_bytex = (t_rem != 13'd0) && (tf_free != 6'd0);

    // FIFO traffic. A transfer's bytes enter or leave the FIFO on the
    // clock the memory answers, so the next transfer sees them.
    logic       tf_push1, tf_push2, tf_flush;
    logic [8:0] tf_d0, tf_d1;
    logic       rf_pop1, rf_pop2, rf_flush;
    logic       tfill_done, rdma_done;

    logic stop_now;      // a CSR0 write with STOP

    assign mac_rst = rst || stop || stop_now;

    // the write strobes
    logic w_rdp, w_rap;
    assign w_rdp = reg_stb && !reg_read && !reg_adr;
    assign w_rap = reg_stb && !reg_read &&  reg_adr;
    assign stop_now = w_rdp && (rap == 2'd0) && reg_din[2];

    assign tfill_done = (st == S_TFILL) && m_req && mem_done && !rst && !stop_now;
    assign rdma_done  = (st == S_RDMA)  && m_req && mem_done && !rst && !stop_now;
    assign tf_push2 = tfill_done && (m_be == 2'b11);
    assign tf_push1 = tfill_done && (m_be != 2'b11);
    assign rf_pop2  = rdma_done && (m_be == 2'b11);
    assign rf_pop1  = rdma_done && (m_be != 2'b11);
    // the first byte (lower address) of a word is on DAL7..0, or on
    // DAL15..8 with BSWP (manual table 1-2); the frame's last byte is marked
    assign tf_d0 = tf_push2 ? {1'b0, bswp ? mem_rdata[15:8] : mem_rdata[7:0]}
                            : {t_rem == 13'd1 && t_tmd1[8],
                               m_be[1] ? mem_rdata[15:8] : mem_rdata[7:0]};
    assign tf_d1 = {t_rem == 13'd2 && t_tmd1[8], bswp ? mem_rdata[7:0] : mem_rdata[15:8]};

    always_ff @(posedge clk) begin
        tf_flush <= 1'b0; rf_flush <= 1'b0;
        rx_drop <= 1'b0; rx_eof_ack <= 1'b0;

        if (rst || stop_now) begin
            // RESET, or STOP: "the equivalent of asserting RESET". All of
            // CSR0 but STOP clears, even if STOP was set already (Am79C90
            // B item 15), and CSR3 clears. RAP clears on RESET only.
            babl <= 1'b0; cerr <= 1'b0; miss <= 1'b0; merr <= 1'b0;
            rint <= 1'b0; tint <= 1'b0; idon <= 1'b0; inea <= 1'b0;
            rxon <= 1'b0; txon <= 1'b0; tdmd <= 1'b0; stop <= 1'b1;
            strt <= 1'b0; init <= 1'b0;
            bswp <= 1'b0; acon <= 1'b0; bcon <= 1'b0;
            st <= S_IDLE; m_req <= 1'b0; m_hold <= 1'b0; m_wr <= 1'b0;
            m_addr <= 24'd0; m_be <= 2'b00; m_wdata <= 16'd0;
            init_pend <= 1'b0; strt_pend <= 1'b0; ib_i <= 4'd0; pcnt <= 14'd0;
            tx_poll_due <= 1'b0; rx_poll_due <= 1'b0;
            tx_poll_now <= 1'b0; rx_poll_now <= 1'b0; bn <= 4'd0;
            tx_idx <= 7'd0; tx_act <= 1'b0; tx_all_in <= 1'b0; tx_buff <= 1'b0;
            tx_done_pend <= 1'b0; tx_retry_pend <= 1'b0; tla_valid <= 1'b0; tla_own <= 1'b0;
            intl_rej <= 1'b0; intl_stuck <= 1'b0;
            rx_idx <= 7'd0; r_own <= 1'b0; r_first <= 1'b0; in_frame <= 1'b0;
            acc_pend <= 1'b0; rp_acc <= 1'b0; rla_valid <= 1'b0; rla_own <= 1'b0;
            tf_flush <= 1'b1; rf_flush <= 1'b1;
            if (rst) begin
                rap <= 2'd0; iadr <= 23'd0; inited <= 1'b0;
                {m_prom, m_intl, m_drty, m_coll, m_dtcr, m_loop, m_dtx, m_drx} <= 8'd0;
                padr <= 48'd0; ladrf <= 64'd0; rdra <= 21'd0; tdra <= 21'd0;
                rlen <= 3'd0; tlen <= 3'd0;
            end else if (w_rap) rap <= reg_din[1:0];
        end else begin
            // ---------------- register writes ----------------
            if (w_rap) rap <= reg_din[1:0];
            if (w_rdp) begin
                case (rap)
                2'd0: begin
                    // write one to clear (manual 1.9.2)
                    if (reg_din[14]) babl <= 1'b0;
                    if (reg_din[13]) cerr <= 1'b0;
                    if (reg_din[12]) miss <= 1'b0;
                    if (reg_din[11]) merr <= 1'b0;
                    if (reg_din[10]) rint <= 1'b0;
                    if (reg_din[9])  tint <= 1'b0;
                    if (reg_din[8])  idon <= 1'b0;
                    if (reg_din[3])  tdmd <= 1'b1;
                    // INEA cannot be set while STOP is set, but can be set
                    // together with INIT or STRT (manual 1.9.2; B item 14)
                    if (!stop || reg_din[0] || reg_din[1]) inea <= reg_din[6];
                    if (reg_din[0] && stop) begin
                        init <= 1'b1; stop <= 1'b0; init_pend <= 1'b1; ib_i <= 4'd0;
                        strt_pend <= reg_din[1];
                        if (reg_din[1]) strt <= 1'b1;
                    end else if (reg_din[1]) begin
                        strt <= 1'b1; stop <= 1'b0;
                        if (init_pend) strt_pend <= 1'b1;
                        else begin
                            rxon <= !m_drx; txon <= !m_dtx;
                            tx_poll_now <= 1'b1; rx_poll_now <= 1'b1;
                        end
                    end
                end
                // CSR1..3 only while stopped; otherwise the write is ignored
                2'd1: if (stop) iadr[15:1] <= reg_din[15:1];
                2'd2: if (stop) iadr[23:16] <= reg_din[7:0];
                default: if (stop) {bswp, acon, bcon} <= reg_din[2:0];
                endcase
            end

            // ---------------- the poll timer: 1.6 ms ----------------
            if (tick) begin
                if (pcnt == 14'd15999) begin
                    pcnt <= 14'd0; tx_poll_due <= 1'b1; rx_poll_due <= 1'b1;
                end else pcnt <= pcnt + 14'd1;
            end

            // ---------------- events from the serial sides ----------------
            if (t_babl) babl <= 1'b1;
            if (t_cerr) cerr <= 1'b1;
            if (t_retry) tx_retry_pend <= 1'b1;
            if (t_done) begin
                tx_done_pend <= 1'b1;
                d_rtry <= t_rtry; d_lcol <= t_lcol; d_uflo <= t_uflo; d_def <= t_def;
                d_lcar <= t_lcar || intl_rej;
                d_buff <= t_uflo && tx_buff;
                d_retries <= t_retries; d_tdr <= t_tdr;
                if (intl_rej) intl_stuck <= 1'b1;
            end
            // Internal loopback with a frame the address filter refuses:
            // LCAR, and no further frame goes out until the chip is
            // initialized again (manual 4.3.1).
            if (r_rej && intl && tx_act) intl_rej <= 1'b1;
            if (r_acc) acc_pend <= 1'b1;

            // ---------------- the controller ----------------
            case (st)
            S_IDLE: begin
                m_hold <= 1'b0;
                if (init_pend) begin
                    st <= S_INIT; ib_i <= 4'd0;
                end else if (tx_retry_pend) begin
                    // a collision to be retried: from the first buffer again
                    tx_retry_pend <= 1'b0; tf_flush <= 1'b1;
                    tx_idx <= f_idx; t_addr <= f_addr; t_rem <= f_rem; t_tmd1 <= f_tmd1;
                    tla_valid <= 1'b0; tx_buff <= 1'b0; tx_all_in <= 1'b0;
                end else if (acc_pend) begin
                    acc_pend <= 1'b0;
                    if (r_own) accept_frame();
                    else begin st <= S_RP1; rp_acc <= 1'b1; end
                end else if (r_eof && !in_frame) begin
                    rx_eof_ack <= 1'b1; rf_flush <= 1'b1;
                end else if (in_frame && r_eof && r_runt) begin
                    // a runt is discarded and its buffer used again (1.8.8)
                    rx_eof_ack <= 1'b1; rf_flush <= 1'b1; in_frame <= 1'b0;
                    rx_idx <= s_idx; r_addr <= s_addr; r_rem <= s_rem; r_hadr <= s_hadr;
                    r_own <= 1'b1; rla_valid <= 1'b0;
                end else if (in_frame && r_eof && rf_cnt == 6'd0) begin
                    st <= r_oflo ? S_ROFL : S_RST3;
                end else if (in_frame && r_rem == 13'd0 && rf_cnt != 6'd0) begin
                    // the buffer is full and the frame goes on: chain
                    if (!rla_valid) st <= S_RLA1;
                    else if (rla_own) st <= S_RREL;
                    else st <= S_RBUF;
                end else if (in_frame && !rla_valid) begin
                    st <= S_RLA1;
                end else if (in_frame && (r_word || r_bytex) &&
                             (m_loop ? r_eof : (rf_cnt >= 6'd16 || r_eof))) begin
                    st <= S_RDMA; bn <= 4'd0; m_hold <= 1'b1;
                end else if (tx_done_pend) begin
                    st <= (d_rtry || d_lcol || d_lcar || d_uflo) ? S_TST3 : S_TST1;
                end else if (tx_act && !intl_stuck && t_rem != 13'd0 && tf_free > 6'd16) begin
                    st <= S_TFILL; bn <= 4'd0; m_hold <= 1'b1;
                end else if (tx_act && t_rem == 13'd0 && !t_tmd1[8] && !tx_buff) begin
                    if (!tla_valid) st <= S_TLA1;
                    else if (tla_own) st <= S_TREL;
                    else tx_buff <= 1'b1;     // the next buffer is not ours
                end else if (tx_act && !t_tmd1[8] && !tla_valid) begin
                    st <= S_TLA1;
                end else if (txon && !tx_act && (tdmd || tx_poll_due || tx_poll_now)) begin
                    st <= S_TP1;
                end else if (rxon && !r_own && !in_frame &&
                             (rx_poll_due || rx_poll_now)) begin
                    st <= S_RP1; rp_acc <= 1'b0;
                end
            end

            // ---- initialization block: 12 words from IADR (1.9.3) ----
            S_INIT: if (!m_req) begin
                issue(1'b0, {iadr, 1'b0} + {19'd0, ib_i, 1'b0}, 2'b11, 16'd0);
            end else if (mem_done) begin
                m_req <= 1'b0;
                case (ib_i)
                4'd0: {m_prom, m_intl, m_drty, m_coll, m_dtcr, m_loop, m_dtx, m_drx} <=
                          {mem_rdata[15], mem_rdata[6:0]};
                4'd1: padr[15:0]   <= mem_rdata;
                4'd2: padr[31:16]  <= mem_rdata;
                4'd3: padr[47:32]  <= mem_rdata;
                4'd4: ladrf[15:0]  <= mem_rdata;
                4'd5: ladrf[31:16] <= mem_rdata;
                4'd6: ladrf[47:32] <= mem_rdata;
                4'd7: ladrf[63:48] <= mem_rdata;
                4'd8: rdra[15:3]   <= mem_rdata[15:3];
                4'd9: begin rdra[23:16] <= mem_rdata[7:0]; rlen <= mem_rdata[15:13]; end
                4'd10: tdra[15:3]  <= mem_rdata[15:3];
                default: begin tdra[23:16] <= mem_rdata[7:0]; tlen <= mem_rdata[15:13]; end
                endcase
                if (ib_i == 4'd11) begin
                    st <= S_IDLE; init_pend <= 1'b0; inited <= 1'b1; idon <= 1'b1;
                    tx_idx <= 7'd0; rx_idx <= 7'd0; r_own <= 1'b0; in_frame <= 1'b0;
                    tx_act <= 1'b0; intl_stuck <= 1'b0; intl_rej <= 1'b0;
                    // DRX and DTX clear RXON and TXON when IDON sets
                    if (m_drx) rxon <= 1'b0;
                    if (m_dtx) txon <= 1'b0;
                    if (strt_pend) begin
                        strt_pend <= 1'b0;
                        rxon <= !m_drx; txon <= !m_dtx;
                        tx_poll_now <= 1'b1; rx_poll_now <= 1'b1;
                    end
                end else ib_i <= ib_i + 4'd1;
            end

            // ---- transmit ring (1.8.4) ----
            S_TP1: if (!m_req) issue(1'b0, desc(tdra, tx_idx, 2'd1), 2'b11, 16'd0);
            else if (mem_done) begin
                m_req <= 1'b0; tdmd <= 1'b0; tx_poll_due <= 1'b0; tx_poll_now <= 1'b0;
                t_tmd1 <= mem_rdata;
                if (!mem_rdata[15]) st <= S_IDLE;            // not ours: poll again later
                else if (!mem_rdata[9]) st <= S_TSKIP;       // no STP: give it back
                else st <= S_TP0;
            end
            S_TSKIP: if (!m_req) issue(1'b1, desc(tdra, tx_idx, 2'd1), 2'b11,
                                       t_tmd1 & 16'h5FFF);
            else if (mem_done) begin
                m_req <= 1'b0; st <= S_IDLE; tint <= 1'b1;
                tx_idx <= tx_nidx; tx_poll_now <= 1'b1;
            end
            S_TP0: if (!m_req) issue(1'b0, desc(tdra, tx_idx, 2'd0), 2'b11, 16'd0);
            else if (mem_done) begin
                m_req <= 1'b0; st <= S_TP2;
                t_addr <= {t_tmd1[7:0], mem_rdata};
            end
            S_TP2: if (!m_req) issue(1'b0, desc(tdra, tx_idx, 2'd2), 2'b11, 16'd0);
            else if (mem_done) begin
                m_req <= 1'b0; st <= S_IDLE;
                t_rem <= blen(mem_rdata[11:0]);
                tx_act <= 1'b1; tx_all_in <= 1'b0; tx_buff <= 1'b0; tla_valid <= 1'b0;
                f_idx <= tx_idx; f_addr <= t_addr; f_rem <= blen(mem_rdata[11:0]); f_tmd1 <= t_tmd1;
                intl_rej <= 1'b0;
                if (intl_stuck) begin
                    // relinquished with LCAR, nothing sent (manual 4.3.1)
                    tx_done_pend <= 1'b1;
                    d_rtry <= 1'b0; d_lcol <= 1'b0; d_uflo <= 1'b0; d_def <= 1'b0;
                    d_lcar <= 1'b1; d_buff <= 1'b0; d_retries <= 4'd0; d_tdr <= 10'd0;
                end
            end
            S_TLA1: if (!m_req) issue(1'b0, desc(tdra, tx_nidx, 2'd1), 2'b11, 16'd0);
            else if (mem_done) begin
                m_req <= 1'b0; tla_tmd1 <= mem_rdata;
                if (mem_rdata[15]) st <= S_TLA0;
                else begin st <= S_IDLE; tla_valid <= 1'b1; tla_own <= 1'b0; end
            end
            S_TLA0: if (!m_req) issue(1'b0, desc(tdra, tx_nidx, 2'd0), 2'b11, 16'd0);
            else if (mem_done) begin
                m_req <= 1'b0; st <= S_TLA2;
                tla_addr <= {tla_tmd1[7:0], mem_rdata};
            end
            S_TLA2: if (!m_req) issue(1'b0, desc(tdra, tx_nidx, 2'd2), 2'b11, 16'd0);
            else if (mem_done) begin
                m_req <= 1'b0; st <= S_IDLE;
                tla_rem <= blen(mem_rdata[11:0]); tla_valid <= 1'b1; tla_own <= 1'b1;
            end
            S_TFILL: if (!m_req) begin
                if (bn != 4'd8 && (t_word || t_bytex) && !tx_retry_pend && !tx_done_pend) begin
                    if (t_word) issue(1'b0, t_addr, 2'b11, 16'd0);
                    else issue(1'b0, t_addr, hi_lane(t_addr[0], bswp) ? 2'b10 : 2'b01, 16'd0);
                end else begin st <= S_IDLE; m_hold <= 1'b0; end
            end else if (mem_done) begin
                m_req <= 1'b0; bn <= bn + 4'd1;
                if (m_be == 2'b11) begin
                    t_addr <= t_addr + 24'd2; t_rem <= t_rem - 13'd2;
                    if (t_rem == 13'd2 && t_tmd1[8]) tx_all_in <= 1'b1;
                end else begin
                    t_addr <= t_addr + 24'd1; t_rem <= t_rem - 13'd1;
                    if (t_rem == 13'd1 && t_tmd1[8]) tx_all_in <= 1'b1;
                end
            end
            S_TREL: if (!m_req) issue(1'b1, desc(tdra, tx_idx, 2'd1), 2'b11, t_tmd1 & 16'h5FFF);
            else if (mem_done) begin
                // a chained buffer is handed back as soon as it is in the FIFO
                m_req <= 1'b0; st <= S_IDLE;
                tx_idx <= tx_nidx; t_addr <= tla_addr; t_rem <= tla_rem; t_tmd1 <= tla_tmd1;
                tla_valid <= 1'b0;
            end
            S_TST3: if (!m_req) issue(1'b1, desc(tdra, tx_idx, 2'd3), 2'b11,
                                      {d_buff, d_uflo, 1'b0, d_lcol, d_lcar, d_rtry, d_tdr});
            else if (mem_done) begin m_req <= 1'b0; st <= S_TST1; end
            S_TST1: if (!m_req) issue(1'b1, desc(tdra, tx_idx, 2'd1), 2'b11,
                                      {1'b0, d_rtry | d_lcol | d_lcar | d_uflo, 1'b0,
                                       d_retries > 4'd1, d_retries == 4'd1, d_def, t_tmd1[9:0]});
            else if (mem_done) begin
                m_req <= 1'b0; st <= S_IDLE; tint <= 1'b1;
                tx_done_pend <= 1'b0; tx_act <= 1'b0; tf_flush <= 1'b1;
                tx_idx <= tx_nidx; tx_poll_now <= 1'b1; tla_valid <= 1'b0;
                // UFLO and BUFF turn the transmitter off (1.9.2 TXON)
                if (d_uflo) txon <= 1'b0;
            end

            // ---- receive ring (1.8.4) ----
            S_RP1: if (!m_req) issue(1'b0, desc(rdra, rx_idx, 2'd1), 2'b11, 16'd0);
            else if (mem_done) begin
                m_req <= 1'b0; rx_poll_due <= 1'b0; rx_poll_now <= 1'b0;
                r_hadr <= mem_rdata[7:0];
                if (mem_rdata[15]) st <= S_RP0;
                else begin
                    st <= S_IDLE;
                    if (rp_acc) begin
                        // no buffer for an accepted frame: MISS (1.8.4)
                        miss <= 1'b1; rx_drop <= 1'b1; rf_flush <= 1'b1;
                    end
                end
            end
            S_RP0: if (!m_req) issue(1'b0, desc(rdra, rx_idx, 2'd0), 2'b11, 16'd0);
            else if (mem_done) begin
                m_req <= 1'b0; st <= S_RP2;
                r_addr <= {r_hadr, mem_rdata};
            end
            S_RP2: if (!m_req) issue(1'b0, desc(rdra, rx_idx, 2'd2), 2'b11, 16'd0);
            else if (mem_done) begin
                m_req <= 1'b0; st <= S_IDLE;
                r_rem <= blen(mem_rdata[11:0]); r_own <= 1'b1;
                if (rp_acc) begin
                    in_frame <= 1'b1; r_first <= 1'b1; rla_valid <= 1'b0;
                    s_idx <= rx_idx; s_addr <= r_addr; s_rem <= blen(mem_rdata[11:0]); s_hadr <= r_hadr;
                end
            end
            S_RLA1: if (!m_req) issue(1'b0, desc(rdra, rx_nidx, 2'd1), 2'b11, 16'd0);
            else if (mem_done) begin
                m_req <= 1'b0; rla_hadr <= mem_rdata[7:0];
                if (mem_rdata[15]) st <= S_RLA0;
                else begin st <= S_IDLE; rla_valid <= 1'b1; rla_own <= 1'b0; end
            end
            S_RLA0: if (!m_req) issue(1'b0, desc(rdra, rx_nidx, 2'd0), 2'b11, 16'd0);
            else if (mem_done) begin
                m_req <= 1'b0; st <= S_RLA2;
                rla_addr <= {rla_hadr, mem_rdata};
            end
            S_RLA2: if (!m_req) issue(1'b0, desc(rdra, rx_nidx, 2'd2), 2'b11, 16'd0);
            else if (mem_done) begin
                m_req <= 1'b0; st <= S_IDLE;
                rla_rem <= blen(mem_rdata[11:0]); rla_valid <= 1'b1; rla_own <= 1'b1;
            end
            S_RDMA: if (!m_req) begin
                if (bn != 4'd8 && (r_word || r_bytex) && in_frame) begin
                    if (r_word)
                        issue(1'b1, r_addr, 2'b11, bswp ? {rf[rf_rp], rf[inc(rf_rp, 6'd1)]}
                                                        : {rf[inc(rf_rp, 6'd1)], rf[rf_rp]});
                    else if (hi_lane(r_addr[0], bswp))
                        issue(1'b1, r_addr, 2'b10, {rf[rf_rp], 8'd0});
                    else
                        issue(1'b1, r_addr, 2'b01, {8'd0, rf[rf_rp]});
                end else begin st <= S_IDLE; m_hold <= 1'b0; end
            end else if (mem_done) begin
                m_req <= 1'b0; bn <= bn + 4'd1;
                if (m_be == 2'b11) begin
                    r_addr <= r_addr + 24'd2; r_rem <= r_rem - 13'd2;
                end else begin
                    r_addr <= r_addr + 24'd1; r_rem <= r_rem - 13'd1;
                end
            end
            S_RREL: if (!m_req) issue(1'b1, desc(rdra, rx_idx, 2'd1), 2'b11,
                                      {6'd0, r_first, 1'b0, r_hadr});
            else if (mem_done) begin
                m_req <= 1'b0; st <= S_IDLE;
                rx_idx <= rx_nidx; r_addr <= rla_addr; r_rem <= rla_rem; r_hadr <= rla_hadr;
                r_first <= 1'b0; rla_valid <= 1'b0;
            end
            S_RBUF: if (!m_req) issue(1'b1, desc(rdra, rx_idx, 2'd1), 2'b11,
                                      {1'b0, 1'b1, 1'b0, r_eof && r_oflo, 1'b0, 1'b1,
                                       r_first, 1'b0, r_hadr});
            else if (mem_done) begin
                // BUFF: the next buffer is not ours; the rest of the frame is lost
                m_req <= 1'b0; st <= S_IDLE; rint <= 1'b1;
                if (r_eof) rx_eof_ack <= 1'b1; else rx_drop <= 1'b1;
                rf_flush <= 1'b1; in_frame <= 1'b0; r_own <= 1'b0;
                rx_idx <= rx_nidx; rla_valid <= 1'b0; rx_poll_now <= 1'b1;
            end
            S_RST3: if (!m_req) issue(1'b1, desc(rdra, rx_idx, 2'd3), 2'b11, {4'd0, r_bytes});
            else if (mem_done) begin m_req <= 1'b0; st <= S_RST1; end
            S_RST1, S_ROFL: if (!m_req) begin
                if (st == S_RST1)
                    issue(1'b1, desc(rdra, rx_idx, 2'd1), 2'b11,
                          {1'b0, r_crc, r_fram, 1'b0, r_crc, 1'b0, r_first, 1'b1, r_hadr});
                else   // OFLO is reported with ENP clear (1.9.4 RMD1)
                    issue(1'b1, desc(rdra, rx_idx, 2'd1), 2'b11,
                          {1'b0, 1'b1, 1'b0, 1'b1, 1'b0, 1'b0, r_first, 1'b0, r_hadr});
            end else if (mem_done) begin
                m_req <= 1'b0; st <= S_IDLE; rint <= 1'b1;
                rx_eof_ack <= 1'b1; in_frame <= 1'b0; rx_idx <= rx_nidx;
                if (rla_valid && rla_own) begin
                    r_own <= 1'b1; r_addr <= rla_addr; r_rem <= rla_rem; r_hadr <= rla_hadr;
                end else begin
                    r_own <= 1'b0; rx_poll_now <= 1'b1;
                end
                rla_valid <= 1'b0;
            end
            default: st <= S_IDLE;
            endcase

            // ---------------- memory error: MERR (1.9.2) ----------------
            if (m_req && mem_err) begin
                merr <= 1'b1; rxon <= 1'b0; txon <= 1'b0;
                m_req <= 1'b0; m_hold <= 1'b0; st <= S_IDLE;
                init_pend <= 1'b0; strt_pend <= 1'b0;
                tx_act <= 1'b0; tx_done_pend <= 1'b0; tx_retry_pend <= 1'b0;
                in_frame <= 1'b0; r_own <= 1'b0; acc_pend <= 1'b0;
                tf_flush <= 1'b1; rf_flush <= 1'b1;
            end
            if (!rxon) begin in_frame <= 1'b0; acc_pend <= 1'b0; end
        end
    end

    task automatic issue(input logic wr, input logic [23:0] a, input logic [1:0] be,
                         input logic [15:0] d);
        m_req <= 1'b1; m_wr <= wr; m_addr <= a; m_be <= be; m_wdata <= d;
    endtask

    task automatic accept_frame();
        in_frame <= 1'b1; r_first <= 1'b1; rla_valid <= 1'b0;
        s_idx <= rx_idx; s_addr <= r_addr; s_rem <= r_rem; s_hadr <= r_hadr;
    endtask

    // ---------------------------------------------------------------
    // FIFO storage
    // ---------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (rst || tf_flush || stop_now) begin
            tf_rp <= 6'd0; tf_wp <= 6'd0; tf_cnt <= 6'd0;
        end else begin
            if (tf_push2) begin
                tf[tf_wp] <= tf_d0; tf[inc(tf_wp, 6'd1)] <= tf_d1;
                tf_wp <= inc(tf_wp, 6'd2);
            end else if (tf_push1) begin
                tf[tf_wp] <= tf_d0; tf_wp <= inc(tf_wp, 6'd1);
            end
            if (tf_pop) tf_rp <= inc(tf_rp, 6'd1);
            tf_cnt <= tf_cnt + (tf_push2 ? 6'd2 : tf_push1 ? 6'd1 : 6'd0) - (tf_pop ? 6'd1 : 6'd0);
        end
        if (rst || rf_flush || r_flush || stop_now) begin
            rf_rp <= 6'd0; rf_wp <= 6'd0; rf_cnt <= 6'd0;
        end else begin
            if (r_push) begin rf[rf_wp] <= r_byte; rf_wp <= inc(rf_wp, 6'd1); end
            if (rf_pop2) rf_rp <= inc(rf_rp, 6'd2);
            else if (rf_pop1) rf_rp <= inc(rf_rp, 6'd1);
            rf_cnt <= rf_cnt + (r_push ? 6'd1 : 6'd0) - (rf_pop2 ? 6'd2 : rf_pop1 ? 6'd1 : 6'd0);
        end
    end

    logic unused;
    assign unused = ^{inited, strt_pend};
endmodule

`default_nettype wire
