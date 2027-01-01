// i82596.sv - Intel 82596 LAN coprocessor: PORT and Channel Attention,
// initialisation, the System Control Block, and the units that do the
// work (i82596_cu, i82596_ru, i82596_tx, i82596_rx).
//
// Sources: the 82596DX/SX data sheet, Intel 290219-006 (November 1995),
// and the 82596CA data sheet in Intel's 1996 Networking databook, whose
// functional description is the same text; page numbers below are
// 290219-006's. The 82586 reference manual (210891-002) for what the
// 82596 keeps of the 82586. doc/i82596.md has the details, the gaps and
// what is modelled without a document.
//
// THE THREE MODES (SYSBUS M1:M0, fig. 15): 10 linear, which MVME16x and
// HP PA-RISC Linux use (sysbus 0x54 and 0x6c); 01 the 32-bit segmented
// mode and 00 the 82586 mode, in which every structure but the data
// buffers is addressed as the SCB's base (from the ISCP) plus a 16-bit
// offset (pp. 15, 26-28), the SCB, the command blocks and the frame and
// buffer descriptors are the 82586's (or near it: the units' headers
// say where), the statistical counters are the 82586's four 16-bit ones
// and the dump area is 170 bytes. 11 is reserved: taken as linear. The
// mode is read from the SCP at the first CA after a reset, so a reset
// (pin, PORT or SCB) and a new SCP is how a host changes it.
//
// ONE CLOCK. The 82596's own clock (CLK on the 82596CA, CLK2/2 on the
// DX) is the enable `clk_en`: every step of initialisation, the SCB, the
// command and receive units and every memory request counts it. The
// serial side runs on TxC and RxC, which are PINS here, sampled at the
// core clock (rc_sync with a tick on every clock), so the core clock
// must be at least twice the faster of them; bits move on their falling
// edges as the data sheet says (p. 12-13).
//
// THE CPU'S SIDE is two pins: PORT (p. 12 and 27) and CA (p. 12). A
// `port_wr` clock is one /PORT strobe with the data bus on `port_d`; the
// chip takes 16 bits per strobe ("two 16-bit write cycles ... the first
// ... reads the first 16 bits, the second activates the PORT command and
// reads the second 16 bits", p. 27): the even word of the bus first,
// then the odd word (D15-0 then D31-16 with LE/BE high). CA is latched
// on its falling edge.
//
// THE MEMORY PORT (AGENTS.md): one request at a time, `mem_req` held
// with a dword address, byte enables and write data until a one-clock
// `mem_ack`; `mem_err` ends it too (read data then reads as ones).
// `mem_lock` is high from the read of a statistical counter's locked
// read-modify-write (p. 34) until its write is acknowledged; no other
// request goes out between the two. i82596_bus.sv runs the real bus
// cycle from this port.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module i82596
#(
    parameter logic [15:0] SEED = 16'hACE1,   // backoff generator
    // the self-test result: the data sheet does not give its format
    parameter logic [31:0] SELFTEST_SIG = 32'hFFC00000
) (
    input  var logic        clk,
    input  var logic        rst,          // RESET pin, high = reset
    input  var logic        clk_en,       // the 82596's clock
    input  var logic        le,           // LE/BE pin: 1 = little endian

    input  var logic        port_wr,      // one clock: a /PORT strobe
    input  var logic [31:0] port_d,
    input  var logic        ca,           // CA pin, active high

    output var logic        int_pin,      // INT/INT pin level, polarity from SYSBUS
    output var logic        irq,          // the interrupt, asserted = 1

    output var logic        mem_req,
    output var logic        mem_we,
    output var logic        mem_lock,
    output var logic [31:0] mem_addr,     // dword aligned
    output var logic [3:0]  mem_be,       // lane i = D(8i+7:8i)
    output var logic [31:0] mem_wdata,
    input  var logic [31:0] mem_rdata,
    input  var logic        mem_ack,
    input  var logic        mem_err,

    input  var logic        txc,
    input  var logic        rxc,
    input  var logic        rxd,
    input  var logic        crs_n,
    input  var logic        cdt_n,
    input  var logic        cts_n,
    output var logic        txd,
    output var logic        rts_n,
    output var logic        lpbk_n,

    // for a testbench and a bridge: the unit states as the SCB shows them
    output var logic [2:0]  cus,
    output var logic [3:0]  rus,
    output var logic [7:0]  sysbus
);

    // ---- pins in ---------------------------------------------------------

    logic txc_fall, rxc_fall, rxd_s, crs_s, cdt_s, cts_s, ca_fall;
    rc_sync u_stxc (.clk, .rst(1'b0), .tick(1'b1), .pin(txc), .level(), .now(),
                    .rise(), .fall(txc_fall));
    rc_sync u_srxc (.clk, .rst(1'b0), .tick(1'b1), .pin(rxc), .level(), .now(),
                    .rise(), .fall(rxc_fall));
    rc_sync u_srxd (.clk, .rst(1'b0), .tick(1'b1), .pin(rxd), .level(rxd_s), .now(),
                    .rise(), .fall());
    rc_sync u_scrs (.clk, .rst(1'b0), .tick(1'b1), .pin(!crs_n), .level(crs_s), .now(),
                    .rise(), .fall());
    rc_sync u_scdt (.clk, .rst(1'b0), .tick(1'b1), .pin(!cdt_n), .level(cdt_s), .now(),
                    .rise(), .fall());
    rc_sync u_scts (.clk, .rst(1'b0), .tick(1'b1), .pin(!cts_n), .level(cts_s), .now(),
                    .rise(), .fall());
    rc_sync u_sca  (.clk, .rst, .tick(clk_en), .pin(ca), .level(), .now(),
                    .rise(), .fall(ca_fall));

    // ---- reset: the pin, a PORT Reset, an SCB Reset ----------------------

    logic soft_rst;               // one clock
    wire  srst = rst || soft_rst;

    // ---- configuration (Configure, pp. 38-42; defaults table 4) ---------

    logic [7:0]  cfg [14];
    logic [47:0] ia;
    logic [63:0] hash;
    // byte 0 in bits 7:0
    localparam logic [111:0] CFG_DEF = {8'h3F, 8'h00, 8'hFF, 8'h40, 8'h00, 8'h00, 8'hF2,
                                        8'h00, 8'h60, 8'h00, 8'h26, 8'h40, 8'hC8, 8'h0E};

    wire [2:0]  c_alen    = cfg[3][2:0];
    wire        c_nosrc   = cfg[3][3];
    wire [1:0]  c_pre     = cfg[3][5:4];
    wire [1:0]  c_lpbk    = cfg[3][7:6];
    wire        lb_int    = (c_lpbk == 2'b01);
    wire        lb_ext    = c_lpbk[1];

    logic        cu_cfg_we, cu_ia_we, cu_hash_clr, cu_hash_set;
    logic [3:0]  cu_cfg_idx;
    logic [2:0]  cu_ia_idx;
    logic [7:0]  cu_cfg_val;
    logic [5:0]  cu_hash_bit;

    always_ff @(posedge clk) begin
        if (srst) begin
            for (int i = 0; i < 14; i++) cfg[i] <= CFG_DEF[8*i +: 8];
            ia <= 48'hffffffffffff;    // the broadcast address until IA Setup (p. 36)
            hash <= 64'd0;
        end else begin
            if (cu_cfg_we) cfg[cu_cfg_idx] <= cu_cfg_val;
            if (cu_ia_we) ia[8*cu_ia_idx +: 8] <= cu_cfg_val;
            if (cu_hash_clr) hash <= 64'd0;
            if (cu_hash_set) hash[cu_hash_bit] <= 1'b1;
        end
    end

    // ---- memory requesters and the arbiter --------------------------------
    // 0: receive unit, 1: control (SCB, PORT, counters, dump), 2: command unit

    logic        ru_req, ru_we, ct_req, ct_we, cu_req, cu_we;
    logic [31:0] ru_addr, ct_addr, cu_addr, ru_wd, ct_wd, cu_wd;
    logic [3:0]  ru_be, ct_be, cu_be;
    logic [2:0]  ackd;
    logic        ct_lock;
    logic        busy;
    logic [1:0]  own;
    logic [31:0] rdat;

    // a locked sequence (a counter's read and write) keeps the bus
    wire [2:0] elig = {cu_req && !ct_lock, ct_req, ru_req && !ct_lock} & ~ackd;
    always_ff @(posedge clk) begin
        if (srst) begin
            busy <= 1'b0; ackd <= 3'd0; own <= 2'd0;
        end else begin
            if (clk_en) ackd <= 3'd0;
            if (busy) begin
                if (mem_ack || mem_err) begin
                    busy <= 1'b0;
                    ackd[own] <= 1'b1;
                    rdat <= mem_err ? 32'hffffffff : mem_rdata;
                end
            end else if (elig != 3'd0) begin
                busy <= 1'b1;
                own <= elig[0] ? 2'd0 : elig[1] ? 2'd1 : 2'd2;
            end
        end
    end
    always_comb begin
        case (own)
        2'd0:    begin mem_we = ru_we; mem_addr = ru_addr; mem_be = ru_be; mem_wdata = ru_wd; end
        2'd1:    begin mem_we = ct_we; mem_addr = ct_addr; mem_be = ct_be; mem_wdata = ct_wd; end
        default: begin mem_we = cu_we; mem_addr = cu_addr; mem_be = cu_be; mem_wdata = cu_wd; end
        endcase
        mem_addr[1:0] = 2'b00;
    end
    assign mem_req   = busy;
    assign mem_lock  = ct_lock;

    // ---- FIFOs -----------------------------------------------------------

    logic       tf_push, tf_pop, tf_flush_tx, tf_flush_cu, tf_empty;
    logic [8:0] tf_din, tf_head;
    logic [6:0] tf_count;
    i82596_fifo #(.W(9), .DEPTH(64)) u_tf (
        .clk, .rst(srst), .flush(tf_flush_tx || tf_flush_cu), .push(tf_push), .din(tf_din),
        .pop(tf_pop), .head(tf_head), .empty(tf_empty), .count(tf_count));

    logic       rf_push, rf_pop, rf_empty;
    logic [8:0] rf_din, rf_head;
    logic [7:0] rf_count;
    i82596_fifo #(.W(9), .DEPTH(128)) u_rf (
        .clk, .rst(srst), .flush(1'b0), .push(rf_push), .din(rf_din),
        .pop(rf_pop), .head(rf_head), .empty(rf_empty), .count(rf_count));

    // ---- control unit state ------------------------------------------------

    logic [31:0] scp, iscp, scb;
    logic        inited;
    logic [1:0]  mode;
    logic        be32, int_low, lock_dis, trg;
    logic [31:0] base;           // the SCB's base address (segmented modes)
    logic [3:0]  stb;            // CX FR CNA RNR as held
    logic [15:0] st_w;           // the status word last written
    logic        tld;            // T: throttle timers loaded
    logic [15:0] ton, toff;
    logic        ca_p;           // a CA waiting
    logic        port_h;         // the first half of a PORT access is in
    logic [15:0] port_lo;
    logic [31:4] port_v;
    logic [1:0]  port_p;         // 1 self-test, 2 dump waiting (from PORT)
    logic [11:0] cnt_p;          // two bits per counter: increments waiting
    logic [2:0]  gap;            // INT deasserted for an edge
    logic        cu_dump_req, cu_dump_done;
    logic [31:0] cu_dump_addr;
    logic        cu_start, cu_resume, cu_suspend, cu_abort;
    logic        ru_start, ru_resume, ru_suspend, ru_abort;
    logic [31:0] cu_a, ru_a;
    logic        ev_cx, ev_cna, ev_fr, ev_rnr;
    logic [5:0]  cnt_inc_u;
    // the 82586 has four counters (fig. 18): no receive collision, no short frame
    wire  [5:0]  cnt_inc = m86 ? {2'b00, cnt_inc_u[3:0]} : cnt_inc_u;
    logic [15:0] last_tx, last_rx;

    // the modes: 10 and 11 linear, 01 32-bit segmented, 00 the 82586's
    wire        lin  = mode[1];
    wire        seg  = !mode[1];
    wire        m86  = (mode == 2'b00);
    // SYSBUS bit 7 (32-bit big endian pointers) is the linear mode's (p. 29)
    wire        be32e = be32 && lin;
    // the 82586 mode has no T bit and no "no more RBDs" states (p. 33)
    wire [3:0]  rus_s = (m86 && (rus == i82596_pkg::RUS_NORBD || rus == i82596_pkg::RUS_NOMORE))
                        ? i82596_pkg::RUS_NORES : rus;
    wire [15:0] st_now = {stb, 1'b0, cus, rus_s, m86 ? 1'b0 : tld, 3'b000};

    // the read data's views (yosys cannot select bits of a function call)
    wire [31:0] rd_w2  = i82596_pkg::get_w2(le, rdat);
    wire [31:0] rd_ptr = i82596_pkg::get_ptr(le, be32e, rdat);
    wire [15:0] rd_wa  = i82596_pkg::get_word(le, rdat, 1'b0);
    wire [15:0] rd_wb  = i82596_pkg::get_word(le, rdat, 1'b1);
    assign sysbus = {be32, 1'b1, int_low, lock_dis, trg, mode, 1'b0};

    typedef enum logic [4:0] {
        C_IDLE, C_I0, C_I1, C_I2, C_I3, C_I4, C_I5, C_I6,
        C_A0, C_A1, C_A2, C_A3, C_A4, C_A5, C_AW,
        C_CW, C_ST, C_CR, C_CNW, C_D, C_DX, C_T0, C_T1
    } ct_t;
    ct_t         cs;
    logic [15:0] cmdw;
    logic [2:0]  ck;             // counter being updated
    logic [6:0]  di;             // dump dword
    logic [31:0] dbase;
    logic        dport;          // the dump is a PORT dump
    // the dump is the 82586 mode's (170 bytes) once the mode is known
    wire         m86d = m86 && inited;
    logic [31:0] cval;

    // the dump area, linear and segmented modes (figure 35, p. 51), one
    // dword at a time; what figure 35 marks "not user defined" reads 0
    // the 82586 mode's (figure 34, 170 bytes): the same registers as words
    // at the 82586's offsets (word n is at byte 2n), the others 0
    function automatic logic [15:0] dump86_w(input logic [6:0] n);
        case (n)
        7'd1:  dump86_w = {cfg[3], cfg[2]};
        7'd2:  dump86_w = {cfg[5], cfg[4]};
        7'd3:  dump86_w = {cfg[7], cfg[6]};
        7'd4:  dump86_w = {cfg[9], cfg[8]};
        7'd5:  dump86_w = {8'h00, cfg[10]};
        7'd6:  dump86_w = ia[15:0];
        7'd7:  dump86_w = ia[31:16];
        7'd8:  dump86_w = ia[47:32];
        7'd9:  dump86_w = last_tx;
        7'd17: dump86_w = last_rx;
        7'd18: dump86_w = hash[15:0];
        7'd19: dump86_w = hash[31:16];
        7'd20: dump86_w = hash[47:32];
        7'd21: dump86_w = hash[63:48];
        default: dump86_w = 16'd0;
        endcase
    endfunction
    wire [31:0] d86 = {dump86_w({di[5:0], 1'b1}), dump86_w({di[5:0], 1'b0})};

    function automatic logic [31:0] dump_dw(input logic [6:0] n);
        case (n)
        7'd0:  dump_dw = {cfg[5], cfg[4], cfg[3], cfg[2]};
        7'd1:  dump_dw = {cfg[9], cfg[8], cfg[7], cfg[6]};
        7'd2:  dump_dw = {cfg[13], cfg[12], cfg[11], cfg[10]};
        7'd3:  dump_dw = {ia[15:8], ia[7:0], 16'h0000};
        7'd4:  dump_dw = ia[47:16];
        7'd5:  dump_dw = {16'h0000, last_tx};
        7'd9:  dump_dw = {hash[15:0], last_rx};
        7'd10: dump_dw = hash[47:16];
        7'd11: dump_dw = {16'h0000, hash[63:48]};
        7'd69: dump_dw = {ton, toff};   // 114h, BUS THROTTLE TIMERS (fig. 35)
        default: dump_dw = 32'd0;
        endcase
    endfunction

    // PORT: two strobes, the even word of the bus then the odd word
    wire [15:0] port_half = port_h ? (le ? port_d[31:16] : port_d[15:0])
                                   : (le ? port_d[15:0]  : port_d[31:16]);

    always_ff @(posedge clk) begin
        soft_rst <= 1'b0;
        if (clk_en) begin
            // commands to the units: high for one clk_en period
            cu_start <= 1'b0; cu_resume <= 1'b0; cu_suspend <= 1'b0; cu_abort <= 1'b0;
            ru_start <= 1'b0; ru_resume <= 1'b0; ru_suspend <= 1'b0; ru_abort <= 1'b0;
            cu_dump_done <= 1'b0;
        end
        if (rst) begin
            scp <= 32'h00FFFFF4;          // the default SCP (p. 24)
            port_h <= 1'b0;
        end
        if (srst) begin
            cs <= C_IDLE;
            inited <= 1'b0;
            mode <= 2'b00; be32 <= 1'b0; int_low <= 1'b0; lock_dis <= 1'b0; trg <= 1'b0;
            stb <= 4'd0; st_w <= 16'd0; tld <= 1'b0;
            ton <= 16'd0; toff <= 16'd0;
            ca_p <= 1'b0; port_p <= 2'd0; cnt_p <= 12'd0; gap <= 3'd0;
            ct_req <= 1'b0; ct_we <= 1'b0; ct_lock <= 1'b0;
            if (!rst) port_h <= 1'b0;
        end else begin
            // ---- PORT ----------------------------------------------------
            if (port_wr) begin
                if (!port_h) begin
                    port_lo <= port_half;
                    port_h <= 1'b1;
                end else begin
                    port_h <= 1'b0;
                    port_v <= {port_half, port_lo[15:4]};
                    case (port_lo[3:0])
                    4'd0: soft_rst <= 1'b1;                                 // Reset
                    4'd1: port_p <= 2'd1;                                   // Self-test
                    4'd2: scp <= {port_half, port_lo[15:4], 4'h0};          // SCP address
                    4'd3: port_p <= 2'd2;                                   // Dump
                    default: ;
                    endcase
                end
            end
            if (ca_fall) ca_p <= 1'b1;

            // ---- events --------------------------------------------------
            if (ev_cx)  stb[3] <= 1'b1;
            if (ev_fr)  stb[2] <= 1'b1;
            if (ev_cna) stb[1] <= 1'b1;
            if (ev_rnr) stb[0] <= 1'b1;
            for (int k = 0; k < 6; k++)
                if (cnt_inc[k] && cnt_p[2*k +: 2] != 2'd3)
                    cnt_p[2*k +: 2] <= cnt_p[2*k +: 2] + 2'd1;

            if (clk_en) begin
                if (gap != 3'd0) gap <= gap - 3'd1;
                case (cs)
                C_IDLE: begin
                    if (port_p == 2'd1) begin
                        cs <= C_T0;
                    end else if (port_p == 2'd2) begin
                        dbase <= {port_v, 4'h0}; dport <= 1'b1; di <= 7'd0;
                        cs <= C_D;
                    end else if (ca_p) begin
                        ca_p <= 1'b0;
                        cs <= inited ? C_A0 : C_I0;
                    end else if (cu_dump_req) begin
                        dbase <= cu_dump_addr; dport <= 1'b0; di <= 7'd0;
                        cs <= C_D;
                    end else if (cnt_p != 12'd0) begin
                        for (int k = 5; k >= 0; k--)
                            if (cnt_p[2*k +: 2] != 2'd0) ck <= 3'(k);
                        cs <= C_CR;
                    end else if (inited && st_now != st_w) begin
                        cs <= C_ST;
                    end
                end

                // ---- initialisation (p. 26-27) ------------------------
                C_I0: begin                          // SCP: SYSBUS
                    if (!ct_req) begin
                        ct_req <= 1'b1; ct_we <= 1'b0; ct_addr <= scp; ct_be <= 4'hf;
                    end else if (ackd[1]) begin
                        ct_req <= 1'b0;
                        mode     <= rd_w2[18:17];
                        trg      <= rd_w2[19];
                        lock_dis <= rd_w2[20];
                        int_low  <= rd_w2[21];
                        be32     <= rd_w2[23];
                        cs <= C_I1;
                    end
                end
                C_I1: begin                          // SCP + 8: the ISCP address
                    if (!ct_req) begin
                        ct_req <= 1'b1; ct_addr <= scp + 32'd8;
                    end else if (ackd[1]) begin
                        ct_req <= 1'b0;
                        iscp <= m86 ? {8'h00, rd_ptr[23:0]} : rd_ptr;
                        cs <= lin ? C_I2 : C_I6;
                    end
                end
                C_I6: begin                          // segmented: ISCP + 0, the SCB offset
                    if (!ct_req) begin
                        ct_req <= 1'b1; ct_addr <= iscp;
                    end else if (ackd[1]) begin
                        ct_req <= 1'b0;
                        scb <= {16'h0000, rd_wb};    // the offset, for now
                        cs <= C_I2;
                    end
                end
                C_I2: begin                          // ISCP + 4: the SCB address
                    if (!ct_req) begin
                        ct_req <= 1'b1; ct_addr <= iscp + 32'd4;
                    end else if (ackd[1]) begin
                        ct_req <= 1'b0;
                        // an absolute address kept as two 16-bit entities (p. 29);
                        // in the segmented modes the base, 24 bits in the 82586's,
                        // which every later offset is added to (p. 26)
                        if (lin) begin
                            scb <= i82596_pkg::get_w2(le, rdat);
                        end else begin
                            base <= m86 ? {8'h00, rd_w2[23:0]} : rd_w2;
                            scb  <= i82596_pkg::seg_addr(m86, rd_w2, scb[15:0]);
                        end
                        cs <= C_I3;
                    end
                end
                C_I3: begin                          // clear BUSY, the ISCP's low byte
                    if (!ct_req) begin
                        ct_req <= 1'b1; ct_we <= 1'b1; ct_addr <= iscp;
                        ct_be <= i82596_pkg::be_byte(le, {1'b0, !le}); ct_wd <= 32'd0;
                    end else if (ackd[1]) begin
                        ct_req <= 1'b0; ct_we <= 1'b0;
                        stb <= 4'b1010;              // CX and CNA (p. 27)
                        cs <= C_I4;
                    end
                end
                C_I4: begin                          // status, and the command word cleared
                    if (!ct_req) begin
                        ct_req <= 1'b1; ct_we <= 1'b1; ct_addr <= scb; ct_be <= 4'hf;
                        ct_wd <= i82596_pkg::put_w2(le, {16'h0000, st_now});
                    end else if (ackd[1]) begin
                        ct_req <= 1'b0; ct_we <= 1'b0;
                        if ((st_now[15:12] & ~st_w[15:12]) != 4'd0 && st_w[15:12] != 4'd0)
                            gap <= 3'd2;
                        st_w <= st_now;
                        inited <= 1'b1;
                        cs <= C_IDLE;
                    end
                end

                // ---- Channel Attention: the SCB command (pp. 30-33) ---------
                C_A0: begin
                    if (!ct_req) begin
                        ct_req <= 1'b1; ct_we <= 1'b0; ct_addr <= scb; ct_be <= 4'hf;
                    end else if (ackd[1]) begin
                        ct_req <= 1'b0;
                        cmdw <= rd_w2[31:16];
                        cs <= C_A1;
                    end
                end
                C_A1: begin
                    stb <= stb & ~cmdw[15:12];       // ACK
                    if (cmdw[7]) begin
                        soft_rst <= 1'b1;            // RESET: as the pin (p. 33)
                    end else if (cmdw[10:8] == 3'd1) begin
                        cs <= C_A2;                  // the CBL address
                    end else if ((cmdw[10:8] == 3'd5 || cmdw[10:8] == 3'd6) && !m86) begin
                        cs <= C_A3;                  // the throttle timers (not in the 82586 mode)
                    end else begin
                        cs <= C_A4;
                    end
                end
                C_A2: begin
                    if (!ct_req) begin
                        ct_req <= 1'b1; ct_addr <= scb + 32'd4;
                    end else if (ackd[1]) begin
                        ct_req <= 1'b0;
                        cu_a <= lin ? rd_ptr : i82596_pkg::seg_addr(m86, base, rd_wa);
                        cu_start <= 1'b1;
                        cs <= C_A4;
                    end
                end
                C_A3: begin
                    if (!ct_req) begin
                        ct_req <= 1'b1; ct_addr <= scb + (lin ? 32'd36 : 32'd32);
                    end else if (ackd[1]) begin
                        ct_req <= 1'b0;
                        ton  <= i82596_pkg::get_word(le, rdat, 1'b1);
                        toff <= i82596_pkg::get_word(le, rdat, 1'b0);
                        tld  <= 1'b1;
                        cs <= C_A4;
                    end
                end
                C_A4: begin
                    // the CU command (Start was given in C_A2) and the RU's
                    case (cmdw[10:8])
                    3'd2: cu_resume <= 1'b1;
                    3'd3: cu_suspend <= 1'b1;
                    3'd4: cu_abort <= 1'b1;
                    default: ;
                    endcase
                    if (cmdw[6:4] == 3'd1) begin
                        cs <= C_A5;
                    end else begin
                        case (cmdw[6:4])
                        3'd2: ru_resume <= 1'b1;
                        3'd3: ru_suspend <= 1'b1;
                        3'd4: ru_abort <= 1'b1;
                        default: ;
                        endcase
                        cs <= C_AW;
                    end
                end
                C_A5: begin
                    if (!ct_req) begin
                        // the RFA address: +8, or the odd word at +4's dword
                        ct_req <= 1'b1; ct_addr <= scb + (lin ? 32'd8 : 32'd4);
                    end else if (ackd[1]) begin
                        ct_req <= 1'b0;
                        ru_a <= lin ? rd_ptr : i82596_pkg::seg_addr(m86, base, rd_wb);
                        ru_start <= 1'b1;
                        cs <= C_AW;
                    end
                end
                C_AW: cs <= C_CW;                    // the units take the command
                C_CW: begin
                    // the units have taken the command: status, command cleared
                    if (!ct_req) begin
                        ct_req <= 1'b1; ct_we <= 1'b1; ct_addr <= scb; ct_be <= 4'hf;
                        ct_wd <= i82596_pkg::put_w2(le, {16'h0000, st_now});
                    end else if (ackd[1]) begin
                        ct_req <= 1'b0; ct_we <= 1'b0;
                        // events not acknowledged: INT again (p. 31)
                        if (st_now[15:12] != 4'd0) gap <= 3'd2;
                        st_w <= st_now;
                        cs <= C_IDLE;
                    end
                end

                // ---- a status change: the status word alone ----------------
                C_ST: begin
                    if (!ct_req) begin
                        ct_req <= 1'b1; ct_we <= 1'b1; ct_addr <= scb;
                        ct_be <= i82596_pkg::be_word(le, 1'b0); ct_wd <= {st_now, st_now};
                        cval[15:0] <= st_now;
                    end else if (ackd[1]) begin
                        ct_req <= 1'b0; ct_we <= 1'b0;
                        // a new event while INT is up: drop it for an edge (p. 31)
                        if ((cval[15:12] & ~st_w[15:12]) != 4'd0 && st_w[15:12] != 4'd0)
                            gap <= 3'd2;
                        st_w <= cval[15:0];
                        cs <= C_IDLE;
                    end
                end

                // ---- a statistical counter: locked read, add one, write -----
                // (p. 34: "read-counter/increment/write-counter ... without
                // relinquishing the bus"); a 32-bit count kept as two words
                C_CR: begin
                    // linear: SCB+12+4k; segmented: SCB+8+4k; the 82586's four
                    // are words, CRC and alignment in the dword at +8, resource
                    // and overrun at +12 (figures 18-20)
                    if (!ct_req) begin
                        ct_req <= 1'b1; ct_we <= 1'b0; ct_lock <= !lock_dis;
                        ct_addr <= m86 ? scb + 32'd8 + {28'd0, ck[1], 2'b00}
                                       : scb + (lin ? 32'd12 : 32'd8) + {27'd0, ck, 2'b00};
                        ct_be <= 4'hf;
                    end else if (ackd[1]) begin
                        ct_req <= 1'b0;
                        cval <= m86 ? {16'h0000, (ck[0] ? rd_wb : rd_wa) + 16'd1}
                                    : i82596_pkg::get_w2(le, rdat) + 32'd1;
                        cs <= C_CNW;
                    end
                end
                C_CNW: begin
                    if (!ct_req) begin
                        ct_req <= 1'b1; ct_we <= 1'b1;
                        ct_be <= m86 ? i82596_pkg::be_word(le, ck[0]) : 4'hf;
                        ct_wd <= m86 ? {2{cval[15:0]}} : i82596_pkg::put_w2(le, cval);
                    end else if (ackd[1]) begin
                        ct_req <= 1'b0; ct_we <= 1'b0; ct_lock <= 1'b0;
                        cnt_p[2*ck +: 2] <= cnt_p[2*ck +: 2] - 2'd1
                                            + {1'b0, cnt_inc[ck] && cnt_p[2*ck +: 2] != 2'd3};
                        cs <= C_IDLE;
                    end
                end

                // ---- the dump area: 76 dwords, and for PORT a closing word --
                C_D: begin
                    if (!ct_req) begin
                        ct_req <= 1'b1; ct_we <= 1'b1; ct_be <= 4'hf;
                        ct_addr <= dbase + {23'd0, di, 2'b00};
                        // the 82586 mode's 170 bytes end with a word
                        ct_be <= (m86d && di == 7'd42) ? i82596_pkg::be_word(le, 1'b0) : 4'hf;
                        ct_wd <= m86d ? i82596_pkg::put_w2(le, d86) : i82596_pkg::put_w2(le, dump_dw(di));
                    end else if (ackd[1]) begin
                        ct_req <= 1'b0; ct_we <= 1'b0;
                        if (di == (m86d ? 7'd42 : 7'd75)) begin
                            cs <= dport ? C_DX : C_IDLE;
                            if (!dport) cu_dump_done <= 1'b1;
                        end else begin
                            di <= di + 7'd1;
                        end
                    end
                end
                C_DX: begin
                    // "an extra word ... a copy of the Dump Area status word
                    // ... C and OK are set" (p. 49), after the 304 bytes
                    // The value is A006, not A000: the Dump command code 6
                    // sits in the low bits of the status word. UNVERIFIED
                    // against a part; MVME167 167Bug 2.3 LANC/DUMP checks
                    // for exactly A006 after a PORT dump.
                    if (!ct_req) begin
                        ct_req <= 1'b1; ct_we <= 1'b1;
                        // after the last byte: 130h, or 0AAh in the 82586 mode
                        ct_addr <= dbase + (m86d ? 32'hA8 : 32'h130);
                        ct_be <= i82596_pkg::be_word(le, m86d);
                        ct_wd <= {2{16'hA006}};
                    end else if (ackd[1]) begin
                        ct_req <= 1'b0; ct_we <= 1'b0;
                        port_p <= 2'd0;
                        cs <= C_IDLE;
                    end
                end

                // ---- PORT self-test: a signature and a result of 0 ----------
                C_T0: begin
                    if (!ct_req) begin
                        ct_req <= 1'b1; ct_we <= 1'b1; ct_be <= 4'hf;
                        ct_addr <= {port_v, 4'h0};
                        ct_wd <= i82596_pkg::put_w2(le, SELFTEST_SIG);
                    end else if (ackd[1]) begin
                        ct_req <= 1'b0; ct_we <= 1'b0;
                        cs <= C_T1;
                    end
                end
                C_T1: begin
                    if (!ct_req) begin
                        ct_req <= 1'b1; ct_we <= 1'b1; ct_be <= 4'hf;
                        ct_addr <= {port_v, 4'h4};
                        ct_wd <= 32'd0;
                    end else if (ackd[1]) begin
                        ct_req <= 1'b0; ct_we <= 1'b0;
                        port_p <= 2'd0;
                        cs <= C_IDLE;
                    end
                end
                default: cs <= C_IDLE;
                endcase
            end
        end
    end

    // ---- the interrupt ------------------------------------------------------
    // Asserted while a written status holds an event not yet acknowledged
    // (p. 31); dropped for two clocks to make a new edge when another event
    // arrives while it is up, or when CA leaves events unacknowledged.
    assign irq = (st_w[15:12] != 4'd0) && (gap == 3'd0) && inited;
    assign int_pin = int_low ? !irq : irq;

    // ---- the units -------------------------------------------------------------

    logic        tx_go, tx_nocrc, tx_abort, tx_ready, tx_restart, tx_done, tx_ok, tx_tdr;
    logic [15:0] tx_tdr_res;
    logic [11:0] tx_st;
    logic        txd_i, rts_i, tx_busy, tx_bit, tx_sending;
    logic [31:0] tx_crc, rx_crc;

    i82596_cu u_cu (
        .clk, .rst(srst), .clk_en, .le, .be32(be32e), .seg, .m86, .base,
        .c_start(cu_start), .c_addr(cu_a), .c_resume(cu_resume), .c_suspend(cu_suspend),
        .c_abort(cu_abort), .cus, .ev_cx, .ev_cna,
        .addr_len(c_alen), .no_src_ins(c_nosrc), .nocrc_ins(cfg[8][4]),
        .fifo_lim(cfg[1][3:0]), .ia_now(ia),
        .cfg_we(cu_cfg_we), .cfg_idx(cu_cfg_idx), .cfg_val(cu_cfg_val),
        .ia_we(cu_ia_we), .ia_idx(cu_ia_idx),
        .hash_clr(cu_hash_clr), .hash_set(cu_hash_set), .hash_bit(cu_hash_bit),
        .dump_req(cu_dump_req), .dump_addr(cu_dump_addr), .dump_done(cu_dump_done),
        .m_req(cu_req), .m_we(cu_we), .m_addr(cu_addr), .m_be(cu_be),
        .m_wd(cu_wd), .m_done(ackd[2]), .m_rd(rdat),
        .tx_go, .tx_nocrc, .tx_abort, .tx_tdr, .tx_tdr_res, .tx_ready, .tx_restart, .tx_done, .tx_ok, .tx_st,
        .tf_push, .tf_flush(tf_flush_cu), .tf_din, .tf_count, .last_tx_status(last_tx));

    i82596_ru u_ru (
        .clk, .rst(srst), .clk_en, .le, .be32(be32e), .seg, .m86, .base,
        .addr_len(c_alen), .no_src_ins(c_nosrc),
        .c_start(ru_start), .c_addr(ru_a), .c_resume(ru_resume), .c_suspend(ru_suspend),
        .c_abort(ru_abort), .rus, .ev_fr, .ev_rnr,
        .save_bf(cfg[2][7]), .pmark(cfg[0][7]),
        .cnt_inc(cnt_inc_u), .last_rx_status(last_rx),
        .m_req(ru_req), .m_we(ru_we), .m_addr(ru_addr), .m_be(ru_be),
        .m_wd(ru_wd), .m_done(ackd[0]), .m_rd(rdat),
        .rf_empty, .rf_head, .rf_pop);

    // Internal loopback (Configure byte 3 bits 7:6 = 01) disconnects the
    // chip from the serial pins and turns its transmitter round into its
    // receiver (210891 3.2, "INT-Loopback"); external loopback (1x)
    // receives while transmitting, and 11 drives LPBK (p. 13 and 24).
    wire t_crs = lb_int ? tx_sending : crs_s;
    wire t_cdt = lb_int ? 1'b0 : cdt_s;
    wire t_cts = lb_int ? 1'b1 : cts_s;

    i82596_tx #(.SEED(SEED)) u_tx (
        .clk, .rst(srst), .txc_fall,
        .crs(t_crs), .cdt(t_cdt), .cts(t_cts),
        .pre_len(c_pre), .ifs(cfg[5]), .slot({cfg[7][2:0], cfg[6]}), .retry(cfg[7][7:4]),
        .exp_prio(cfg[4][6:4]), .tonocrs(cfg[8][3]), .disbof(cfg[13][7]),
        .go(tx_go), .ready(tx_ready), .nocrc(tx_nocrc), .abort(tx_abort),
        .tdr(tx_tdr), .tdr_res(tx_tdr_res),
        .f_empty(tf_empty), .f_data(tf_head), .f_pop(tf_pop), .f_flush(tf_flush_tx),
        .restart(tx_restart), .done(tx_done), .ok(tx_ok), .st(tx_st),
        .txd(txd_i), .rts_n(rts_i), .busy(tx_busy), .bit_en(tx_bit), .sending(tx_sending),
        .crc_out(tx_crc));

    assign txd    = lb_int ? 1'b1 : txd_i;
    assign rts_n  = lb_int ? 1'b1 : rts_i;
    assign lpbk_n = !(c_lpbk == 2'b11);

    logic rx_active;
    i82596_rx u_rx (
        .clk, .rst(srst),
        .rxc_fall(lb_int ? txc_fall : rxc_fall),
        .rxd(lb_int ? txd_i : rxd_s),
        .crs(lb_int ? tx_sending : crs_s),
        .cdt(lb_int ? 1'b0 : cdt_s),
        .enable(lb_int || lb_ext || !tx_busy),
        .addr_len(c_alen), .ia, .hash,
        .prm(cfg[8][0]), .bc_dis(cfg[8][1]),
        .mc_all(!cfg[11][5]),           // table 4: 1 = disabled
        .multi_ia(cfg[13][6]), .min_len(cfg[10]),
        .crc_mem(!cfg[11][2]),          // table 4: 1 = CRC not transferred
        .f_push(rf_push), .f_data(rf_din), .f_room(rf_count < 8'd125),
        .active(rx_active), .crc_out(rx_crc));

    wire unused = &{1'b0, rd_w2[15:0], rd_ptr[31:24], tx_bit, rx_active, tx_crc, rx_crc, rf_count[7], cval[31:16],
                    trg, mode, sysbus, cmdw[11], cmdw[3:0]};

endmodule

`default_nettype wire
