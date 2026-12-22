// ncr53c710_bus.sv - the 53C710 core behind its Bus Mode 1 (68030-like)
// host bus: slave cycles on CS/ and AS/, bus arbitration with BR/, BG/
// and BGACK/, and master cycles with AS/, DS/ and STERM/ or BERR/.
//
// Source: NCR 53C710/53C710-1 Electrical Specifications Manual, June 1992:
// slave read and write sequences (pp. 7, 10), host bus arbitration
// (p. 13), master read and write sequences (pp. 18, 24). Pin directions
// from the data manual's table 3-1 (pp. 3-1..3-5).
//
// Every pin goes through two synchronising flops; BCLK and SCLK are
// levels whose rising edges, seen on the core clock, are the chip's BCLK
// and SCLK. The core clock must therefore be several times either. The
// bus is sampled on BCLK's rising edge, as the timing diagrams draw it.
//
// Modelled: a slave access with the three wait states the sequence gives
// (select, wait, wait, then SLACK/ and the data), released when AS/ goes;
// STERM/ driven with SLACK/ when DCNTL EA is set (p. 2-10); one transfer
// per bus ownership, with BERR/ alone a bus fault, BERR/ with HALT/ a
// retry (p. 2-9), CS/ during the chip's own cycle its own registers
// (p. 5-17); a fairness gap of five BCLK between ownerships (p. 4-32).
// Not modelled (doc: gaps): Bus Mode 2 (BS low), cache-line and
// programmable bursts (CBREQ/ is never asserted), BOFF/, MUX mode, host
// parity checking, fast arbitration.
//
// Pin levels: `*_n` are active low as on the package; `*_oe` = 1 drives.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module ncr53c710_bus #(
    parameter int unsigned STO_TICKS = 6250000
) (
    input  var logic        clk,
    input  var logic        bclk,
    input  var logic        sclk,
    input  var logic        reset_n,
    input  var logic        big_lit,
    input  var logic        bs,         // 1 = Bus Mode 1; mode 2 is a gap

    input  var logic [31:0] a_in,
    output var logic [31:0] a_out,
    output var logic        a_oe,
    input  var logic [31:0] d_in,
    output var logic [31:0] d_out,
    output var logic        d_oe,
    input  var logic [3:0]  dp_in,
    output var logic [3:0]  dp_out,
    output var logic        dp_oe,
    input  var logic [1:0]  siz_in,
    output var logic [1:0]  siz_out,
    output var logic        ctl_oe,     // AS/, DS/, R_W/, SIZ while master
    input  var logic        as_n_in,
    output var logic        as_n_out,
    output var logic        ds_n_out,
    input  var logic        rw_in,      // R_W/: 1 = read
    output var logic        rw_out,
    input  var logic        cs_n,
    output var logic        slack_n,
    input  var logic        sterm_n_in,
    output var logic        sterm_n_out,
    output var logic        sterm_oe,
    input  var logic        berr_n_in,
    input  var logic        halt_n_in,
    output var logic        br_n,
    input  var logic        bg_n,
    input  var logic        boff_n,     // not modelled (doc: gaps)
    input  var logic        bgack_n_in,
    output var logic        bgack_n_out,
    output var logic        bgack_oe,
    output var logic        master_n,
    output var logic        fetch_n,
    output var logic        irq_n,
    output var logic        cback_n_out,
    output var logic        cback_oe,
    output var logic        cbreq_n,
    output var logic [2:0]  fc,
    output var logic [1:0]  sc,
    output var logic        ups0,
    output var logic        mst_oe,     // FC, SC, UPS0, CBREQ/, A(31-6) driven

    // SCSI, as the core has them
    input  var logic [7:0]  db_n,
    input  var logic        dbp_n,
    input  var logic        bsy_n,
    input  var logic        sel_n,
    input  var logic        atn_n,
    input  var logic        req_n,
    input  var logic        ack_n,
    input  var logic        cd_n,
    input  var logic        io_n,
    input  var logic        msg_n,
    input  var logic        rst_n,
    output var logic [7:0]  db_pull,
    output var logic        dbp_pull,
    output var logic        bsy_pull,
    output var logic        sel_pull,
    output var logic        atn_pull,
    output var logic        req_pull,
    output var logic        ack_pull,
    output var logic        cd_pull,
    output var logic        io_pull,
    output var logic        msg_pull,
    output var logic        rst_pull,
    output var logic [7:0]  sdir,
    output var logic        sdirp,
    output var logic        bsydir,
    output var logic        seldir,
    output var logic        rstdir,
    output var logic        igs,
    output var logic        tgs
);

    // ---- synchronised pins ------------------------------------------------

    localparam int NS = 11;
    wire [NS-1:0] raw = {bclk, sclk, reset_n, as_n_in, cs_n, rw_in, sterm_n_in,
                         berr_n_in, halt_n_in, bg_n, bgack_n_in};
    logic [NS-1:0] s1, s2;
    logic [1:0]    s3;             // BCLK and SCLK one clock later: edges
    always_ff @(posedge clk) begin
        s1 <= raw;
        s2 <= s1;
        s3 <= s2[10:9];
    end
    wire bclk_rise = s2[10] && !s3[1];
    wire sclk_rise = s2[9] && !s3[0];
    wire rst       = !s2[8];
    wire as_n      = s2[7];
    wire cs_s_n    = s2[6];
    wire rw_s      = s2[5];
    wire sterm_s_n = s2[4];
    wire berr_s_n  = s2[3];
    wire halt_s_n  = s2[2];
    wire bg_s_n    = s2[1];
    wire bgack_s_n = s2[0];
    logic [31:0] a_s1, a_s2, d_s1, d_s2;
    logic [1:0]  siz_s1, siz_s2;
    always_ff @(posedge clk) begin
        a_s1 <= a_in;   a_s2 <= a_s1;
        d_s1 <= d_in;   d_s2 <= d_s1;
        siz_s1 <= siz_in; siz_s2 <= siz_s1;
    end

    // ---- the core ---------------------------------------------------------

    logic        c_cs, c_rw;
    logic [3:0]  c_a, c_be;
    logic [31:0] c_din, c_dout;
    logic        c_dout_oe;
    logic        m_req, m_wr, m_fetch;
    logic [31:0] m_addr, m_wdata;
    logic [1:0]  m_siz;
    logic        c_mack, c_merr, c_mself;
    logic [31:0] c_mrdata;
    logic        c_irq, zmode, muxmode, ea, tt1;

    ncr53c710 #(.STO_TICKS(STO_TICKS)) u_core (
        .clk, .rst, .sclk_en(sclk_rise), .bclk_en(bclk_rise), .big_lit,
        .cs(c_cs), .rw(c_rw), .a(c_a), .be(c_be), .din(c_din), .dout(c_dout),
        .dout_oe(c_dout_oe),
        .mreq(m_req), .mwr(m_wr), .maddr(m_addr), .msiz(m_siz), .mwdata(m_wdata),
        .mfetch(m_fetch), .mrdata(c_mrdata), .mack(c_mack), .merr(c_merr),
        .mself(c_mself),
        .irq(c_irq), .abrt_n(dp_in[3]), .fc, .sc, .ups0, .tt1, .zmode, .muxmode, .ea,
        .db_n, .dbp_n, .bsy_n, .sel_n, .atn_n, .req_n, .ack_n, .cd_n, .io_n,
        .msg_n, .rst_n,
        .db_pull, .dbp_pull, .bsy_pull, .sel_pull, .atn_pull, .req_pull,
        .ack_pull, .cd_pull, .io_pull, .msg_pull, .rst_pull,
        .sdir, .sdirp, .bsydir, .seldir, .rstdir, .igs, .tgs
    );

    // the lanes an A1..A0 / SIZ access uses (data manual p. 2-6, table 3-1
    // SIZ: 00 long, 01 byte, 10 word)
    function automatic logic [3:0] lanes(input logic [1:0] ad, input logic [1:0] s,
                                         input logic big);
        logic [3:0] l;
        logic [1:0] b0, b1;
        b0 = big ? ~ad : ad;
        b1 = big ? ~(ad + 2'd1) : (ad + 2'd1);
        l = 4'b0000;
        unique case (s)
            2'b01:   l[b0] = 1'b1;
            2'b10:   begin l[b0] = 1'b1; l[b1] = 1'b1; end
            default: l = 4'b1111;
        endcase
        lanes = l;
    endfunction

    // ---- slave cycles -----------------------------------------------------

    typedef enum logic [2:0] { SL_IDLE, SL_W1, SL_W2, SL_W3, SL_ACK, SL_END } sl_t;
    sl_t         sl;
    logic [31:0] sl_data;
    logic        sl_read;

    // ---- master cycles ----------------------------------------------------

    typedef enum logic [2:0] { MS_IDLE, MS_REQ, MS_OWN, MS_WAIT, MS_REL, MS_GAP } ms_t;
    ms_t         ms;
    logic [2:0]  gap;
    logic        own, m_as, m_ds;

    always_ff @(posedge clk) begin
        c_cs <= 1'b0;
        c_mack <= 1'b0;
        c_merr <= 1'b0;
        c_mself <= 1'b0;

        // slave: CS/ validated on a rising BCLK with AS/ (p. 7), three
        // wait states, then SLACK/ until AS/ goes
        unique case (sl)
        SL_IDLE: if (bclk_rise && !as_n && !cs_s_n && !own) begin
            sl_read <= rw_s;
            sl <= SL_W1;
        end
        SL_W1: if (bclk_rise) sl <= SL_W2;
        SL_W2: if (bclk_rise) sl <= SL_W3;
        SL_W3: if (bclk_rise) begin
            // the access itself: one core clock
            c_cs <= 1'b1;
            c_rw <= sl_read;
            c_a <= a_s2[5:2];
            c_be <= lanes(a_s2[1:0], siz_s2, big_lit);
            c_din <= d_s2;
            sl <= SL_ACK;
        end
        SL_ACK: begin
            if (c_cs) sl_data <= c_dout;
            if (as_n) sl <= SL_END;
        end
        default: sl <= SL_IDLE;
        endcase

        // master: request, grant, one transfer, release (pp. 13, 18, 24)
        unique case (ms)
        MS_IDLE: if (m_req && sl == SL_IDLE) ms <= MS_REQ;
        MS_REQ: if (bclk_rise && !bg_s_n && bgack_s_n && as_n && sterm_s_n) begin
            own <= 1'b1;
            ms <= MS_OWN;
        end
        MS_OWN: if (bclk_rise) begin
            m_as <= 1'b1;
            m_ds <= !m_wr;              // a read's DS/ with AS/; a write's next
            ms <= MS_WAIT;
        end
        MS_WAIT: if (bclk_rise) begin
            m_ds <= 1'b1;
            if (!berr_s_n && !halt_s_n) begin
                // BERR/ with HALT/: run the cycle again (p. 2-9)
                m_as <= 1'b0; m_ds <= 1'b0;
                ms <= MS_OWN;
            end else if (!berr_s_n) begin
                c_merr <= 1'b1;
                m_as <= 1'b0; m_ds <= 1'b0;
                ms <= MS_REL;
            end else if (!sterm_s_n) begin
                c_mack <= 1'b1;
                c_mself <= !cs_s_n;     // the board selected this chip
                c_mrdata <= d_s2;
                m_as <= 1'b0; m_ds <= 1'b0;
                ms <= MS_REL;
            end
        end
        MS_REL: begin
            own <= 1'b0;
            gap <= 3'd0;
            ms <= MS_GAP;
        end
        MS_GAP: if (bclk_rise) begin
            // fairness delay between ownerships (p. 4-32: 5 to 8 BCLK)
            if (gap == 3'd4) ms <= MS_IDLE;
            else gap <= gap + 3'd1;
        end
        default: ms <= MS_IDLE;
        endcase

        if (rst) begin
            sl <= SL_IDLE; ms <= MS_IDLE; own <= 1'b0; m_as <= 1'b0; m_ds <= 1'b0;
            gap <= 3'd0; c_cs <= 1'b0; c_rw <= 1'b1; c_a <= 4'd0; c_be <= 4'd0;
            c_din <= 32'd0; sl_data <= 32'd0; sl_read <= 1'b1; c_mrdata <= 32'd0;
        end
    end

    wire slave_ack = (sl == SL_ACK);
    wire slave_rd  = slave_ack && sl_read;
    wire [31:0] rd_data = c_cs ? c_dout : sl_data;

    // odd parity per byte lane on everything the chip drives (CTEST7 EVP,
    // even parity, is not modelled: doc gaps)
    function automatic logic [3:0] par(input logic [31:0] v);
        par = {~^v[31:24], ~^v[23:16], ~^v[15:8], ~^v[7:0]};
    endfunction

    wire out_ok = !zmode;
    assign d_out       = own ? m_wdata : rd_data;
    assign d_oe        = out_ok && ((own && m_wr && m_as) || slave_rd);
    assign dp_out      = par(d_out);
    assign dp_oe       = d_oe;
    assign a_out       = m_addr;
    assign a_oe        = out_ok && own;
    assign siz_out     = m_siz;
    assign as_n_out    = !m_as;
    assign ds_n_out    = !m_ds;
    assign rw_out      = !m_wr;
    assign ctl_oe      = out_ok && own;
    assign slack_n     = !(out_ok && slave_ack);
    assign sterm_n_out = 1'b0;
    assign sterm_oe    = out_ok && ea && slave_ack;
    assign br_n        = !(out_ok && ms == MS_REQ);
    assign bgack_n_out = 1'b0;
    assign bgack_oe    = out_ok && own;
    assign master_n    = !(out_ok && own);
    assign fetch_n     = !(out_ok && m_req && m_fetch);
    assign irq_n       = !c_irq;
    // CBACK/ is driven high (deasserted) in answer to CS/ (table 3-1)
    assign cback_n_out = 1'b1;
    assign cback_oe    = out_ok && (sl != SL_IDLE);
    assign cbreq_n     = 1'b1;
    assign mst_oe      = out_ok && own;

    wire unused = ^{bs, boff_n, muxmode, tt1, c_dout_oe, a_s2[31:6], dp_in[2:0]};

endmodule

`default_nettype wire
