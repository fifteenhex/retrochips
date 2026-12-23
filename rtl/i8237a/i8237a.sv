// i8237a.sv - Intel 8237A programmable DMA controller (8237A, -4, -5).
//
// Source: the 8237A/8237A-4/8237A-5 data sheet in the 1983 Intel
// Microprocessors and Peripherals Handbook, pp. 2-88..2-102
// (doc/i8237a.md gives the page of every rule used here and keeps the
// list of what is modelled without a document).
//
// Four channels, each with base and current address and word count
// registers and a six-bit mode register; one command register, status,
// request and mask registers, the temporary register of a memory-to-
// memory transfer and the byte pointer flip-flop. A service is the
// data sheet's state sequence, one state per CLK period:
//
//   SI   idle: the requests are sampled
//   S0   HRQ is out, HLDA is awaited
//   S1   the upper address byte goes out on the data bus with ADSTB
//        (only when it has changed, after the first transfer)
//   S2   DACK, the read strobe (and an extended write)
//   S3   the late write strobe; READY sampled
//   SW   wait states while READY is low (or the memory port has not
//        answered)
//   S4   the transfer is complete; EOP is driven on a terminal count
//   S11..S14, S21..S24   the read and write halves of a memory-to-
//        memory transfer through the temporary register
//   SC   a cascade channel's service: DACK only, while its DREQ stays
//
// One clock. `clk_en` is one CLK period of the real part, so the core
// runs at any FPGA clock; every state lasts one `clk_en`. The register
// port and the memory port act on clocks, at any rate.
//
// INPUTS ARE SYNCHRONOUS. DREQ, HLDA, READY and EOP are sampled on
// `clk_en` as levels; i8237a_bus puts the pins through two flops first.
// Two cores on one clock can therefore be cascaded wire to wire (one's
// HRQ to the other's DREQ, its DACK to the first's HLDA), as a PC/AT's
// two are.
//
// REGISTER PORT. `cs` with `rd` or `wr` high is one access, on that
// clock, to the register A3..A0 selects (pp. 2-94, 2-95). It is accepted
// only in the Program Condition: HLDA low and no service past S0
// (p. 2-91, p. 2-95). `dout` is what a read returns now and `dout_oe`
// is true for the registers the data sheet says the chip drives (p. 2-89).
//
// MEMORY PORT (bus master, the retrochips convention). A held request:
// `mem_req` stays high, with `mem_wr`, `mem_addr` (the 8237A's sixteen
// address bits), `mem_ch` (the channel, so the board adds its page or
// map bits) and `mem_wdata` steady, until the board answers `mem_done`
// (one clock; `mem_rdata` valid on it) or `mem_err` (one clock; the
// service ends as an external EOP would end it -- the board's abort, not
// a feature of the part). `mem_fly` = 1 is a fly-by transfer: the data
// goes between memory and the device holding DACK, and the board routes
// it -- for a write transfer (`mem_wr` = 1) `mem_wdata` is `dev_din`,
// the byte the device holding DACK puts on the bus, passed through for as
// long as the request is held (the 8237A never holds it); for
// a read transfer (`mem_wr` = 0) `mem_rdata` is kept in `dev_dout` for
// the device. `mem_fly` = 0 is a memory-to-memory transfer: channel 0
// reads into the temporary register, channel 1 writes it. The request
// is issued when the real part's memory strobe starts and the state
// waiting on READY does not end until it is answered, so a slow memory
// is wait states, as READY low is.
//
// DEVICE SIDE. `dack` are the DACK pins at the programmed sense and
// `dack_on` the same as asserted = 1. `dev_rd_stb` is one clock at the
// end of the /IOR of a write transfer (the device's byte has been read)
// and `dev_wr_stb` one clock at the end of the /IOW of a read transfer
// (the device takes `dev_dout`).
//
// PIN-LEVEL STATE for i8237a_bus: AEN, ADSTB, the strobes as asserted
// levels, A7..A0, and what the chip drives on DB7..DB0 in an active
// cycle (A15..A8 in S1, the temporary register in the write half of a
// memory-to-memory transfer). `rdy_smp` is true in the states whose end
// samples READY, which is where a bus layer answers the memory port.
//
// /EOP: `eop_in` = 1 when the line is low (anyone pulling it), `eop_pull`
// = 1 when this chip pulls it (a terminal count). The board owns the
// wired-OR and the pull-up (p. 2-89).
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module i8237a (
    input  var logic        clk,
    input  var logic        rst,        // RESET pin, synchronous
    input  var logic        clk_en,     // one CLK period

    // register port
    input  var logic        cs,
    input  var logic        rd,
    input  var logic        wr,
    input  var logic [3:0]  a,
    input  var logic [7:0]  din,
    output var logic [7:0]  dout,
    output var logic        dout_oe,

    // requests and the hold handshake
    input  var logic [3:0]  dreq,       // DREQ pin levels
    output var logic [3:0]  dack,       // DACK pin levels (programmed sense)
    output var logic [3:0]  dack_on,    // DACK asserted
    output var logic        hrq,
    input  var logic        hlda,
    input  var logic        ready,
    input  var logic        eop_in,     // 1 = /EOP low
    output var logic        eop_pull,   // 1 = this chip pulls /EOP low
    output var logic        dev_tc,     // with a device strobe: it is the terminal-count transfer's

    // memory port
    output var logic        mem_req,
    output var logic        mem_wr,
    output var logic        mem_fly,
    output var logic [15:0] mem_addr,
    output var logic [1:0]  mem_ch,
    output var logic [7:0]  mem_wdata,
    input  var logic [7:0]  mem_rdata,
    input  var logic        mem_done,
    input  var logic        mem_err,

    // device side of a fly-by transfer
    input  var logic [7:0]  dev_din,
    output var logic [7:0]  dev_dout,
    output var logic        dev_rd_stb,
    output var logic        dev_wr_stb,

    // pin-level state of an active cycle
    output var logic        aen,
    output var logic        adstb,
    output var logic [7:0]  a_lo,
    output var logic        adb_oe,
    output var logic [7:0]  adb_out,
    output var logic        memr,
    output var logic        memw,
    output var logic        ior_out,
    output var logic        iow_out,
    output var logic        rdy_smp,
    output var logic [4:0]  st_out      // the state, for test benches
);
    // ---------------------------------------------------------------
    // states
    // ---------------------------------------------------------------
    typedef enum logic [4:0] {
        SI, S0, S1, S2, S3, SW, S4,
        S11, S12, S13, S14, S21, S22, S23, S24, SC
    } st_t;
    st_t st, nxt, sw_ret, sw_ret_n;
    assign st_out = st;

    // ---------------------------------------------------------------
    // registers (p. 2-90, Figure 3)
    // ---------------------------------------------------------------
    logic [15:0] base_addr [4];
    logic [15:0] base_cnt  [4];
    logic [15:0] cur_addr  [4];
    logic [15:0] cur_cnt   [4];
    logic [5:0]  mode      [4];     // mode register bits 7..2
    logic [7:0]  cmd;
    logic [3:0]  mask, sreq, tcst;
    logic [7:0]  temp;
    logic        ff;
    logic [1:0]  prio;              // highest-priority channel when rotating

    // command register (p. 2-93)
    wire c_m2m   = cmd[0];
    wire c_hold  = cmd[1] && cmd[0];
    wire c_dis   = cmd[2];
    wire c_comp  = cmd[3] && !cmd[0];
    wire c_rot   = cmd[4];
    wire c_ext   = cmd[5] && !c_comp;
    wire c_dreql = cmd[6];
    wire c_dackh = cmd[7];

    // ---------------------------------------------------------------
    // requests and priority (pp. 2-90, 2-92, 2-93)
    // ---------------------------------------------------------------
    wire [3:0] dreq_on = c_dreql ? ~dreq : dreq;
    wire [3:0] req     = (dreq_on & ~mask) | sreq;

    logic       pick_any;
    logic [1:0] pick;
    always_comb begin
        pick_any = 1'b0;
        pick     = 2'd0;
        for (int k = 3; k >= 0; k--) begin
            logic [1:0] c;
            c = c_rot ? 2'(prio + 2'(k)) : 2'(k);
            if (req[c]) begin
                pick_any = 1'b1;
                pick     = c;
            end
        end
    end

    // ---------------------------------------------------------------
    // the active service
    // ---------------------------------------------------------------
    logic [1:0] ch;            // channel being served
    logic       m2m;           // a memory-to-memory service
    logic       dack_act;      // DACK out for ch
    logic [7:0] hi;            // A15..A8 last put out with ADSTB
    logic       eop_seen;      // external /EOP (or mem_err) during this transfer
    logic       acc_pend, acc_wr, acc_fly;
    logic [15:0] acc_addr;
    logic [1:0] acc_ch;
    logic [7:0] acc_wdata;
    logic [7:0] dev_q;

    wire [1:0] m_type = mode[ch][1:0];   // 00 verify, 01 write, 10 read, 11 illegal
    wire       m_auto = mode[ch][2];
    wire       m_dec  = mode[ch][3];
    wire [1:0] m_mode = mode[ch][5:4];   // 00 demand, 01 single, 10 block, 11 cascade
    wire       t_wr   = m_type == 2'b01;
    wire       t_rd   = m_type == 2'b10;

    // a transfer may finish when READY is high and the memory port has
    // answered whatever was asked of it
    wire acc_ok  = !acc_pend || mem_done || mem_err;
    wire go      = ready && acc_ok;

    // the terminal count: the word count rolls from 0 to FFFFh (p. 2-93)
    wire tc_fly  = cur_cnt[ch] == 16'd0;
    wire tc_m2m  = cur_cnt[1] == 16'd0;
    assign eop_pull = (st == S4 && !m2m && tc_fly) || (st == S24 && tc_m2m);

    wire in_xfer = (st == S1 || st == S2 || st == S3 || st == SW || st == S4 ||
                    st == S11 || st == S12 || st == S13 || st == S14 ||
                    st == S21 || st == S22 || st == S23 || st == S24);
    wire ext_now = in_xfer && eop_in && !eop_pull;
    wire ext_eop = eop_seen || ext_now || (acc_pend && mem_err);

    // the next address of channel c, and whether its upper byte moves
    function automatic logic [15:0] step(input logic [15:0] v, input logic dec);
        step = dec ? v - 16'd1 : v + 16'd1;
    endfunction
    wire [15:0] nx_addr = step(cur_addr[ch], m_dec);

    // a fly-by transfer: S4 ends the service, or goes on to S1 or S2
    wire f_term  = tc_fly || ext_eop;
    wire f_more  = !f_term && (m_mode == 2'b10 ||
                               (m_mode == 2'b00 && (dreq_on[ch] || sreq[ch])));
    // a memory-to-memory transfer goes on until a TC or an EOP
    wire m_term  = tc_m2m || ext_eop;

    // ---------------------------------------------------------------
    // next state
    // ---------------------------------------------------------------
    always_comb begin
        nxt      = st;
        sw_ret_n = sw_ret;
        case (st)
            SI:  if (!c_dis && pick_any) nxt = S0;
            S0:  if (c_dis || !pick_any) nxt = SI;
                 else if (hlda) begin
                     if (mode[pick][5:4] == 2'b11)    nxt = SC;
                     else if (c_m2m && pick == 2'd0)  nxt = S11;
                     else                             nxt = S1;
                 end
            S1:  nxt = S2;
            S2:  if (!c_comp) nxt = S3;
                 else if (go) nxt = S4;
                 else begin nxt = SW; sw_ret_n = S4; end
            S3:  if (go) nxt = S4; else begin nxt = SW; sw_ret_n = S4; end
            SW:  if (go) nxt = sw_ret;
            S4:  if (!f_more) nxt = SI;
                 else if (nx_addr[15:8] != hi) nxt = S1;
                 else nxt = S2;
            S11: nxt = S12;
            S12: nxt = S13;
            S13: if (go) nxt = S14; else begin nxt = SW; sw_ret_n = S14; end
            S14: nxt = S21;
            S21: nxt = S22;
            S22: nxt = S23;
            S23: if (go) nxt = S24; else begin nxt = SW; sw_ret_n = S24; end
            S24: nxt = m_term ? SI : S11;
            SC:  if (!req[ch]) nxt = SI;
            default: nxt = SI;
        endcase
    end

    // states that sample READY at their end (p. 2-90, Figures 13, 14)
    assign rdy_smp = (st == S3 || st == SW || st == S13 || st == S23 ||
                      (st == S2 && c_comp));

    // ---------------------------------------------------------------
    // the memory request, issued as the memory strobe starts
    // ---------------------------------------------------------------
    // the write strobe of a fly-by write transfer, and of the write half
    // of a memory-to-memory transfer, starts in S3 (S23) for a late write
    // and in S2 (S22) for an extended write or compressed timing
    wire wr_early = c_ext || c_comp;
    wire issue_frd = clk_en && nxt == S2 && st != S2 && !m2m && t_rd;
    wire issue_fwr = clk_en && !m2m && t_wr &&
                     ((wr_early && nxt == S2 && st != S2) || (!wr_early && nxt == S3));
    wire issue_mrd = clk_en && nxt == S12;
    wire issue_mwr = clk_en && ((c_ext && nxt == S22) || (!c_ext && nxt == S23));

    assign mem_req   = acc_pend;
    assign mem_wr    = acc_wr;
    assign mem_fly   = acc_fly;
    assign mem_addr  = acc_addr;
    assign mem_ch    = acc_ch;
    assign mem_wdata = acc_fly ? dev_din : acc_wdata;
    assign dev_dout  = dev_q;

    // the end of the device strobe: the transfer completes into S4
    wire into_s4 = clk_en && nxt == S4 && st != S4;
    assign dev_rd_stb = into_s4 && t_wr;
    assign dev_wr_stb = into_s4 && t_rd;
    // /EOP comes in the S4 the strobe leads into; a device sampling T/C with
    // its strobe needs to know it on the strobe's own clock
    assign dev_tc     = into_s4 && !m2m && tc_fly;

    // ---------------------------------------------------------------
    // pin-level state
    // ---------------------------------------------------------------
    wire w_half = st == S21 || st == S22 || st == S23 || st == S24 ||
                  (st == SW && sw_ret == S24);
    wire r_wait = st == SW && sw_ret == S14;
    wire [15:0] out_addr = m2m ? (w_half ? cur_addr[1] : cur_addr[0]) : cur_addr[ch];

    assign aen     = in_xfer;
    assign adstb   = st == S1 || st == S11 || st == S21;
    assign a_lo    = out_addr[7:0];
    assign adb_oe  = adstb || (st == S22 || st == S23 || st == S24 ||
                               (st == SW && sw_ret == S24));
    assign adb_out = adstb ? out_addr[15:8] : temp;

    wire f_rd_side = !m2m && (st == S2 || st == S3 || (st == SW && sw_ret == S4));
    wire f_wr_side = !m2m && ((st == S2 && wr_early) || st == S3 ||
                              (st == SW && sw_ret == S4));
    assign memr    = (f_rd_side && t_rd) || st == S12 || st == S13 || r_wait;
    assign memw    = (f_wr_side && t_wr) || st == S23 || (st == SW && sw_ret == S24) ||
                     (st == S22 && c_ext);
    assign ior_out = f_rd_side && t_wr;
    assign iow_out = f_wr_side && t_rd;

    assign hrq = st != SI;

    for (genvar i = 0; i < 4; i++) begin : g_dack
        assign dack_on[i] = dack_act && ch == 2'(i);
        assign dack[i]    = c_dackh ? dack_on[i] : !dack_on[i];
    end

    // ---------------------------------------------------------------
    // register port (pp. 2-94, 2-95, Figures 5, 6, 7)
    // ---------------------------------------------------------------
    wire prog  = !hlda && (st == SI || st == S0);
    wire r_acc = cs && rd && prog;
    wire w_acc = cs && wr && prog;

    wire [15:0] rd_v = a[0] ? cur_cnt[a[2:1]] : cur_addr[a[2:1]];
    always_comb begin
        dout    = 8'h00;
        dout_oe = 1'b0;
        if (!a[3]) begin
            dout    = ff ? rd_v[15:8] : rd_v[7:0];
            dout_oe = r_acc;
        end else if (a[2:0] == 3'd0) begin
            dout    = {dreq_on | sreq, tcst};
            dout_oe = r_acc;
        end else if (a[2:0] == 3'd5) begin
            dout    = temp;
            dout_oe = r_acc;
        end
    end

    // ---------------------------------------------------------------
    // the one sequential block
    // ---------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (rst) begin
            // RESET: command, status, request, temporary and the
            // flip-flop cleared, the mask set, the Idle cycle (p. 2-89)
            st       <= SI;
            sw_ret   <= S4;
            cmd      <= 8'h00;
            tcst     <= 4'h0;
            sreq     <= 4'h0;
            temp     <= 8'h00;
            ff       <= 1'b0;
            mask     <= 4'hf;
            prio     <= 2'd0;
            ch       <= 2'd0;
            m2m      <= 1'b0;
            dack_act <= 1'b0;
            hi       <= 8'h00;
            eop_seen <= 1'b0;
            acc_pend <= 1'b0;
            acc_wr   <= 1'b0;
            acc_fly  <= 1'b0;
            acc_addr <= 16'h0000;
            acc_ch   <= 2'd0;
            acc_wdata <= 8'h00;
            dev_q    <= 8'h00;
        end else begin
            // ---- the memory port's answer ----
            if (acc_pend && (mem_done || mem_err)) begin
                acc_pend <= 1'b0;
                if (mem_done && !acc_wr) begin
                    if (acc_fly) dev_q <= mem_rdata;
                    else         temp  <= mem_rdata;
                end
            end
            if (acc_pend && mem_err)
                eop_seen <= 1'b1;

            if (clk_en) begin
                st     <= nxt;
                sw_ret <= sw_ret_n;
                if (ext_now)
                    eop_seen <= 1'b1;

                // ---- the grant ----
                if (st == S0 && nxt != SI && nxt != S0) begin
                    ch       <= pick;
                    m2m      <= nxt == S11;
                    eop_seen <= 1'b0;
                    if (c_rot) prio <= pick + 2'd1;
                    if (nxt == SC) dack_act <= 1'b1;
                end
                if (st == S1 && !m2m) begin
                    dack_act <= 1'b1;
                    hi       <= cur_addr[ch][15:8];
                end

                // ---- the memory request ----
                if (issue_frd || issue_fwr || issue_mrd || issue_mwr) begin
                    acc_pend  <= 1'b1;
                    acc_wr    <= issue_fwr || issue_mwr;
                    acc_fly   <= issue_frd || issue_fwr;
                    // from S4 the address is the one S4 is stepping to
                    acc_addr  <= issue_mwr ? cur_addr[1] : issue_mrd ? cur_addr[0] :
                                 (st == S4) ? nx_addr : cur_addr[ch];
                    acc_ch    <= issue_mwr ? 2'd1 : (issue_mrd ? 2'd0 : ch);
                    acc_wdata <= temp;
                end

                // ---- the end of a fly-by transfer (S4) ----
                if (st == S4) begin
                    cur_addr[ch] <= nx_addr;
                    cur_cnt[ch]  <= cur_cnt[ch] - 16'd1;
                    eop_seen     <= 1'b0;
                    if (f_term) begin
                        // EOP: status TC bit, the request reset, and the
                        // mask set unless autoinitialising (p. 2-89)
                        tcst[ch] <= 1'b1;
                        sreq[ch] <= 1'b0;
                        if (m_auto) begin
                            cur_addr[ch] <= base_addr[ch];
                            cur_cnt[ch]  <= base_cnt[ch];
                        end else
                            mask[ch] <= 1'b1;
                    end
                    if (nxt == SI) dack_act <= 1'b0;
                end

                // ---- memory-to-memory (p. 2-92) ----
                if (st == S14 && !c_hold)
                    cur_addr[0] <= step(cur_addr[0], mode[0][3]);
                if (st == S24) begin
                    cur_addr[1] <= step(cur_addr[1], mode[1][3]);
                    cur_cnt[1]  <= cur_cnt[1] - 16'd1;
                    eop_seen    <= 1'b0;
                    if (m_term) begin
                        for (int c = 0; c < 2; c++) begin
                            tcst[c] <= 1'b1;
                            sreq[c] <= 1'b0;
                            if (mode[c][2]) begin
                                cur_addr[c] <= base_addr[c];
                                cur_cnt[c]  <= base_cnt[c];
                            end else
                                mask[c] <= 1'b1;
                        end
                    end
                end

                // ---- cascade ----
                if (st == SC && nxt == SI) dack_act <= 1'b0;
            end

            // ---- register reads: the flip-flop, the status TC bits ----
            if (r_acc) begin
                if (!a[3]) ff <= !ff;
                if (a == 4'h8) tcst <= 4'h0;
            end

            // ---- register writes ----
            if (w_acc) begin
                if (!a[3]) begin
                    if (!a[0]) begin
                        if (ff) begin
                            base_addr[a[2:1]][15:8] <= din;
                            cur_addr[a[2:1]][15:8]  <= din;
                        end else begin
                            base_addr[a[2:1]][7:0] <= din;
                            cur_addr[a[2:1]][7:0]  <= din;
                        end
                    end else begin
                        if (ff) begin
                            base_cnt[a[2:1]][15:8] <= din;
                            cur_cnt[a[2:1]][15:8]  <= din;
                        end else begin
                            base_cnt[a[2:1]][7:0] <= din;
                            cur_cnt[a[2:1]][7:0]  <= din;
                        end
                    end
                    ff <= !ff;
                end else case (a[2:0])
                    3'd0: cmd <= din;
                    3'd1: sreq[din[1:0]] <= din[2];
                    3'd2: mask[din[1:0]] <= din[2];
                    3'd3: mode[din[1:0]] <= din[7:2];
                    3'd4: ff <= 1'b0;
                    3'd5: begin
                        // Master Clear: as RESET (p. 2-94)
                        cmd  <= 8'h00;
                        tcst <= 4'h0;
                        sreq <= 4'h0;
                        temp <= 8'h00;
                        ff   <= 1'b0;
                        mask <= 4'hf;
                        st   <= SI;
                        prio <= 2'd0;
                    end
                    3'd6: mask <= 4'h0;
                    default: mask <= din[3:0];
                endcase
            end
        end
    end
endmodule

`default_nettype wire
