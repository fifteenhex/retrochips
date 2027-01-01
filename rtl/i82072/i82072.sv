// i82072.sv - Intel 82072 CHMOS high integration floppy disk controller.
//
// Source: Intel 82072 data sheet, order 290122-002, November 1986 ("ADVANCE
// INFORMATION"), pp. 3-32..3-74 of the 1987 Microprocessor and Peripheral
// Handbook vol. 2; Intel AP-289 "Designing with the 82072" for what the
// sheet leaves out. doc/i82072.md gives the page for every rule and lists
// what is modelled without a document.
//
// What the part is: an 8272A command set (minus the SCAN commands, p. 3-37
// Table 2) with a 16-byte FIFO, a data rate select register, a write
// precompensator, motor timers and an analogue data separator on chip, plus
// four commands of its own: CONFIGURE, DUMPREG, MOTOR ON/OFF and RELATIVE
// SEEK. There is no VERSION and no PERPENDICULAR MODE command (Table 58).
//
// ONE CLOCK. `osc_en` is one 24 MHz oscillator period (p. 3-37, "all
// internal timings are referenced to this clock"); the core runs at any
// faster FPGA clock. The internal clock t5 is 3, 6, 10 or 12 oscillator
// periods at 1M, 500k, 300k and 250k bit/s (p. 3-70 note 3); the drive
// delays of SPECIFY count in it (Table 11).
//
// HOST PORT: the registers with the strobes decoded. `cs` with `rd` or `wr`
// for one clock is an access; A0 = 0 reads the Main Status Register and
// writes the Data Rate Select Register, A0 = 1 is the data port (Table 1
// p. 3-33). `dout` is valid on the clock of a read, whose side effects
// (popping the FIFO or a result byte, clearing the result interrupt) land
// on that clock's edge. The real strobes are i82072_bus.sv.
//
// DMA PORT: the chip's own. `dack` is /DACK asserted (a level); `dma_rd`/
// `dma_wr` are one-clock strobes, each the end of the /RD or /WR of one
// /DACK cycle (a byte moved). DRQ falls as /DACK rises for the last byte
// the FIFO can give or take (p. 3-40). `tc` is the TC pin's level.
//
// DRIVE: pin levels, active high as on the package (Table 1): RDY = 1 is
// ready, WP = 1 protected, TRK0 = 1 on track 0, a rising edge on IDX is an
// index pulse and one on RDDATA a flux transition.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module i82072 #(
    parameter int unsigned SWR_LEN = 96,  // oscillator periods a software reset is held (4 us)
    parameter int unsigned HOLD    = 8,   // oscillator periods RQM is low after a byte
    parameter int unsigned DAM_WIN = 64   // bytes after an ID field to find its data mark
) (
    input  var logic       clk,
    input  var logic       rst,           // RESET pin, synchronous, active high
    input  var logic       osc_en,        // one clk per 24 MHz oscillator period

    // host port
    input  var logic       cs,
    input  var logic       rd,
    input  var logic       wr,
    input  var logic       a0,
    input  var logic [7:0] din,
    output var logic [7:0] dout,
    output var logic       dout_oe,

    // DMA port
    input  var logic       dack,
    input  var logic       dma_rd,
    input  var logic       dma_wr,
    input  var logic [7:0] dma_din,
    output var logic [7:0] dma_dout,
    input  var logic       tc,
    output var logic       drq,
    output var logic       intr,

    // drive
    input  var logic       idx,
    input  var logic       trk0,
    input  var logic       wp,
    input  var logic       rdy,
    input  var logic       rddata,
    input  var logic       dw,            // external data window: ignored (doc, Gaps)
    output var logic [1:0] ds,            // DS1, DS0
    output var logic       hdsel,
    output var logic       motor,
    output var logic       hdl,
    output var logic       stp,
    output var logic       dir,
    output var logic       we,
    output var logic       wrdata,
    output var logic       mfm,
    output var logic       vco_ld,
    output var logic       pd             // in power down (not a pin)
);

    // ---- resets: the RESET pin, a software reset, power down ------------
    //
    // DSR bit 7 resets the chip as the pin does and clears itself (p. 3-41,
    // Figure 5); the DSR keeps its other bits. Bit 6 is power down: a
    // software reset held until a hardware or software reset (p. 3-41).
    // The PCNs survive both (p. 3-41, p. 3-58); only the pin clears them
    // ("all registers, except those set by the SPECIFY command, are
    // cleared", p. 3-34).

    logic [6:0] swr_cnt;
    logic       pd_q;
    logic       epll;
    logic [2:0] precomp;
    logic [1:0] drate;
    wire        swr_on = swr_cnt != 7'd0;
    wire        irst = rst || swr_on || pd_q;

    wire msr_rd = cs && rd && !a0;
    wire dsr_wr = cs && wr && !a0;
    wire dat_rd = cs && rd &&  a0;
    wire dat_wr = cs && wr &&  a0;

    always_ff @(posedge clk) begin
        if (rst) begin
            swr_cnt <= 7'd0;
            pd_q    <= 1'b0;
            epll    <= 1'b0;
            precomp <= 3'd0;
            drate   <= 2'd2;               // 0x02: 250 kbit/s (p. 3-41)
        end else begin
            if (osc_en && swr_on && !pd_q)
                swr_cnt <= swr_cnt - 7'd1;
            if (dsr_wr) begin
                epll    <= din[5];
                precomp <= din[4:2];
                drate   <= din[1:0];
                if (din[7]) begin
                    swr_cnt <= 7'(SWR_LEN);
                    pd_q    <= din[6];
                end else if (din[6])
                    pd_q <= 1'b1;
            end
        end
    end
    assign pd = pd_q;

    // ---- internal clock and cell length ---------------------------------

    logic [3:0] t5_len;
    always_comb
        case (drate)
            2'd0:    t5_len = 4'd6;        // 500 kbit/s
            2'd1:    t5_len = 4'd10;       // 300 kbit/s
            2'd2:    t5_len = 4'd12;       // 250 kbit/s
            default: t5_len = 4'd3;        // 1 Mbit/s
        endcase
    wire [5:0] half = {t5_len, 2'b00};

    logic [3:0] t5c;
    wire        t5_en = osc_en && (t5c == t5_len - 4'd1);
    always_ff @(posedge clk)
        if (irst || (osc_en && t5c >= t5_len - 4'd1))
            t5c <= 4'd0;
        else if (osc_en)
            t5c <= t5c + 4'd1;

    // ---- drive inputs ---------------------------------------------------

    logic idx_rise, trk0_s, wp_s, rdy_s, rdd_rise, tc_s;
    rc_sync u_idx  (.clk, .rst(irst), .tick(osc_en), .pin(idx),
                    .level(), .now(), .rise(idx_rise), .fall());
    rc_sync u_trk0 (.clk, .rst(irst), .tick(1'b1), .pin(trk0),
                    .level(), .now(trk0_s), .rise(), .fall());
    rc_sync u_wp   (.clk, .rst(irst), .tick(1'b1), .pin(wp),
                    .level(), .now(wp_s), .rise(), .fall());
    rc_sync u_rdy  (.clk, .rst(irst), .tick(1'b1), .pin(rdy),
                    .level(), .now(rdy_s), .rise(), .fall());
    rc_sync u_rdd  (.clk, .rst(irst), .tick(1'b1), .pin(rddata),
                    .level(), .now(), .rise(rdd_rise), .fall());
    rc_sync u_tc   (.clk, .rst(irst), .tick(1'b1), .pin(tc),
                    .level(), .now(tc_s), .rise(), .fall());

    // ---- SPECIFY and CONFIGURE ------------------------------------------
    //
    // SPECIFY's values survive a reset (p. 3-34). CONFIGURE's return to the
    // defaults of p. 3-34 and p. 3-60: no implied seek, FIFO on, polling
    // off, threshold 1, precompensation from track 0, MOFF 110, MON 0101.

    logic [3:0] srt, hut;
    logic [6:0] hlt;
    logic       nd;
    logic       hsda, eis, efifo, poll;
    logic [2:0] moff;
    logic [3:0] mon, fifothr;
    logic [7:0] pretrk;
    logic [7:0] sc_eot;

    // ---- commands -------------------------------------------------------

    typedef enum logic [4:0] {
        OP_READ, OP_READDEL, OP_WRITE, OP_WRITEDEL, OP_READID, OP_FORMAT, OP_READTRK,
        OP_RECAL, OP_SIS, OP_SPECIFY, OP_SDS, OP_SEEK, OP_RSEEK, OP_CONFIG,
        OP_MOTOR, OP_DUMPREG, OP_INVALID
    } op_t;

    // decode on the low five bits (the upper three carry MT, MFM, SK, the
    // motor's drive and state, the relative seek's direction); bit 7
    // separates SEEK from RELATIVE SEEK (Table 58, pp. 3-47..3-50).
    // READ TRACK is 0x000010 (Table 58).
    function automatic op_t decode(input logic b7, input logic [4:0] b);
        case (b)
            5'b00110: decode = OP_READ;
            5'b00010: decode = OP_READTRK;
            5'b01100: decode = OP_READDEL;
            5'b00101: decode = OP_WRITE;
            5'b01001: decode = OP_WRITEDEL;
            5'b01010: decode = OP_READID;
            5'b01101: decode = OP_FORMAT;
            5'b00111: decode = OP_RECAL;
            5'b01000: decode = OP_SIS;
            5'b00011: decode = OP_SPECIFY;
            5'b00100: decode = OP_SDS;
            5'b01111: decode = b7 ? OP_RSEEK : OP_SEEK;
            5'b10011: decode = OP_CONFIG;
            5'b01011: decode = OP_MOTOR;
            5'b01110: decode = OP_DUMPREG;
            default:  decode = OP_INVALID;
        endcase
    endfunction

    function automatic logic [3:0] cmd_len(input op_t o);
        case (o)
            OP_READ, OP_READDEL, OP_WRITE, OP_WRITEDEL, OP_READTRK: cmd_len = 4'd9;
            OP_FORMAT:                                  cmd_len = 4'd6;
            OP_CONFIG:                                  cmd_len = 4'd4;
            OP_SPECIFY, OP_SEEK, OP_RSEEK:              cmd_len = 4'd3;
            OP_READID, OP_RECAL, OP_SDS:                cmd_len = 4'd2;
            default:                                    cmd_len = 4'd1;
        endcase
    endfunction

    function automatic logic [15:0] crc_upd(input logic [15:0] c, input logic [7:0] b);
        logic [15:0] x;
        x = c;
        for (int i = 7; i >= 0; i--)
            x = {x[14:0], 1'b0} ^ ((x[15] ^ b[i]) ? 16'h1021 : 16'h0000);
        crc_upd = x;
    endfunction

    typedef enum logic [1:0] {PH_CMD, PH_EXEC, PH_RES} ph_t;
    ph_t        ph;
    op_t        op;
    logic [7:0] cmd [9];
    logic [3:0] cmd_i;
    logic [7:0] res [10];
    logic [3:0] res_i, res_n;
    logic [3:0] hold;                      // RQM low after a byte
    logic       res_int;                   // the result phase's interrupt

    // ---- the FIFO -------------------------------------------------------

    logic [7:0] fifo [16];
    logic [3:0] fwp, frp;
    logic [4:0] fcnt;
    wire  [4:0] depth = efifo ? 5'd1 : 5'd16;
    wire  [4:0] thr   = {1'b0, fifothr} + 5'd1;   // <threshold>, 1..16 (p. 3-39)

    logic xfer_on, xdir, xstop;            // xdir 1 = host to disk
    logic rlatch, wlatch, sflush;

    wire r_cond = fcnt != 5'd0 &&
                  (rlatch || sflush || efifo || fcnt >= 5'd16 - thr);
    wire w_cond = !xstop && fcnt < depth &&
                  (wlatch || fcnt <= (efifo ? 5'd0 : thr));
    wire req    = xfer_on && !tc_seen && (xdir ? w_cond : r_cond);
    wire last_b = xdir ? (fcnt == depth - 5'd1) : (fcnt == 5'd1);

    // ---- drives: PCN, seeks and their interrupts -------------------------

    logic [7:0] pcn [4];
    logic [3:0] busy;                      // MSR D3..D0
    logic [3:0] int_pend;
    logic [7:0] sst0 [4];                  // ST0 for SENSE INTERRUPT STATUS
    logic [1:0] sis_pick;                  // the lowest drive with one pending
    always_comb begin
        sis_pick = 2'd0;
        for (int i = 3; i >= 0; i--)
            if (int_pend[i]) sis_pick = 2'(i);
    end

    // ---- the serial side --------------------------------------------------

    logic       rx_en, rx_mark, rx_fmam;
    logic [7:0] rx_byte;
    logic       tx_valid, tx_take, tx_busy;
    logic [7:0] tx_byte;
    logic [1:0] tx_kind;
    logic [2:0] pc_clks;

    i82072_mfm u_mfm (
        .clk, .rst(irst), .osc_en, .half, .fm(!mfm_q),
        .rd_edge(rdd_rise), .rx_en, .rx_byte, .rx_mark, .rx_fmam,
        .tx_valid, .tx_byte, .tx_kind, .tx_take, .tx_busy,
        .pc(pc_clks), .wrdata
    );
    assign we = tx_busy;

    // the address-mark parser: an A1 run of three makes the next byte a mark;
    // the CRC restarts at the first A1 of a run
    logic [1:0]  a1n;
    logic [15:0] crc;
    // FM: the mark byte is itself the address mark, and the CRC starts
    // with it (no A1s; Figure 13 p. 3-56)
    wire  [15:0] crc_n = rx_mark ? crc_upd((a1n == 2'd0) ? 16'hffff : crc, 8'ha1)
                       : rx_fmam ? crc_upd(16'hffff, rx_byte)
                                 : crc_upd(crc, rx_byte);
    wire ev_am = rx_en && ((!rx_mark && !rx_fmam && a1n == 2'd3 && mfm) || rx_fmam);

    always_ff @(posedge clk)
        if (irst) begin
            a1n <= 2'd0;
            crc <= 16'hffff;
        end else if (rx_en) begin
            crc <= crc_n;
            if (rx_mark)
                a1n <= (a1n == 2'd3) ? 2'd3 : a1n + 2'd1;
            else
                a1n <= 2'd0;
        end

    // ---- the execution sequencer ------------------------------------------

    typedef enum logic [4:0] {
        X_IDLE, X_SEL, X_MOTOR, X_RDY, X_ISEEK, X_HLT, X_START, X_FIND,
        X_ID, X_DAM, X_RDATA, X_RCRC, X_GAP2, X_WRITE, X_WWAIT, X_NEXT,
        X_DRAIN, X_SDS, X_FIDX, X_FMT, X_END, X_TCW, X_RTIDX
    } xs_t;
    xs_t xs;

    logic [1:0]  drv;
    logic        hds;
    logic [7:0]  cur_c, cur_h, cur_r, cur_n;
    logic [19:0] xtmr;                     // in t5 periods
    logic [5:0]  icnt;                     // index pulses to wait (motor on)
    logic [1:0]  idx_n;                    // index pulses while searching
    logic [7:0]  rt_n;                     // READ TRACK: sectors read
    logic [14:0] bcnt;
    logic [15:0] wi;                       // write sequence position
    logic [15:0] wcrc;
    logic [7:0]  id_c, id_h, id_r, id_n;
    logic        id_seen, wc_c, bc_c, skip, cm_stop, tc_seen;
    logic        f_en, f_de, f_or, f_nd, f_nw, f_ma, f_cm, f_dd, f_wc, f_bc, f_md,
                 f_nr, f_ec, f_se;
    logic [1:0]  f_ic;
    typedef enum logic [4:0] {
        F_GAP4A, F_SYNC0, F_IAM, F_FC, F_GAP1,
        F_SYNC1, F_IDA1, F_FE, F_ID, F_IDCRC, F_GAP2,
        F_SYNC2, F_DA1, F_FB, F_DATA, F_DCRC, F_GAP3, F_GAP4B
    } fseg_t;
    fseg_t       fseg;                     // FORMAT: the field being written
    logic [7:0]  fsec;                     // FORMAT: sectors written
    logic [7:0]  fid [4];                  // FORMAT: the ID from the host

    // the command's fields (Table 58, p. 3-50)
    wire        c_mt   = cmd[0][7];
    wire        c_mfm  = cmd[0][6];
    wire        c_sk   = cmd[0][5];
    wire [1:0]  c_ds   = cmd[1][1:0];
    wire        c_hds  = cmd[1][2];
    wire [7:0]  c_eot  = cmd[6];
    wire [7:0]  c_dtl  = cmd[8];
    wire        is_wr  = op == OP_WRITE || op == OP_WRITEDEL;
    wire        is_fmt = op == OP_FORMAT;
    wire        is_rid = op == OP_READID;
    wire        is_rt  = op == OP_READTRK;
    wire        xop    = is_wr || is_fmt || is_rt || op == OP_READ || op == OP_READDEL;

    // sector length, and the bytes that cross the FIFO: DTL when N = 0
    // (p. 3-50 DTL, p. 3-53)
    wire [2:0]  n_eff  = (is_fmt ? cmd[2][2:0] : cur_n[2:0]);
    wire [14:0] slen   = 15'd128 << n_eff;
    wire [14:0] xlen   = (!is_fmt && cur_n == 8'd0 && c_dtl < 8'd128) ? {7'd0, c_dtl} : slen;

    // motor on and off counts in index pulses (pp. 3-61, 3-62)
    wire [5:0]  mon_cnt  = hsda ? {1'b0, mon, 1'b0} : {2'd0, mon};
    wire [5:0]  moff_cnt = hsda ? {moff, 3'b100} : {1'b0, moff, 2'b10};

    // write precompensation (Table 5, 5A p. 3-42), from PRETRK on
    always_comb begin
        if (!mfm_q || precomp == 3'd7 || pcn[drv] < pretrk)   // none in FM (unverified)
            pc_clks = 3'd0;
        else if (precomp == 3'd0)
            pc_clks = (drate == 2'd3) ? 3'd1 : 3'd3;
        else
            pc_clks = precomp;
    end

    // the bytes written: a data field (16 + L + 3), or a FORMAT track
    logic [7:0] fifo_head;
    assign fifo_head = fifo[frp];
    // A data field is written as its sync (12 bytes of 00h in MFM, 6 in FM),
    // the three A1 marks (MFM only), the data mark, the data, the CRC and
    // one byte of gap fill (4Eh, FFh in FM): Figures 12 and 13, p. 3-56.
    // `wam` is the index of the data mark, `dlast` that of the first CRC byte.
    wire  [15:0] wam   = mfm_q ? 16'd15 : 16'd6;
    wire  [15:0] dlast = wam + 16'd1 + {1'b0, slen};
    wire  [7:0]  gapb  = mfm_q ? 8'h4e : 8'hff;
    wire  [1:0]  amk   = mfm_q ? 2'd0 : 2'd3;     // FM marks carry their own clock pattern
    always_comb begin
        tx_kind = 2'd0;
        tx_byte = 8'h00;
        if (xs == X_WRITE) begin
            if (mfm_q && wi >= 16'd12 && wi < 16'd15) begin
                tx_kind = 2'd1;
                tx_byte = 8'ha1;
            end else if (wi == wam) begin
                tx_kind = amk;
                tx_byte = (op == OP_WRITEDEL) ? 8'hf8 : 8'hfb;
            end else if (wi > wam && wi < dlast)
                tx_byte = (wi - wam - 16'd1 < {1'b0, xlen} && fcnt != 5'd0) ? fifo_head : 8'h00;
            else if (wi == dlast)
                tx_byte = wcrc[15:8];
            else if (wi == dlast + 16'd1)
                tx_byte = wcrc[7:0];
            else if (wi == dlast + 16'd2)
                tx_byte = gapb;
        end else if (xs == X_FMT) begin
            case (fseg)
                F_GAP4A, F_GAP1, F_GAP2, F_GAP3, F_GAP4B: tx_byte = gapb;
                F_IAM:   begin tx_kind = 2'd2; tx_byte = 8'hc2; end
                F_FC:    begin tx_kind = amk; tx_byte = 8'hfc; end
                F_IDA1, F_DA1: begin tx_kind = 2'd1; tx_byte = 8'ha1; end
                F_FE:    begin tx_kind = amk; tx_byte = 8'hfe; end
                F_ID:    tx_byte = (fcnt != 5'd0) ? fifo_head : 8'h00;
                F_IDCRC, F_DCRC: tx_byte = (wi == 16'd0) ? wcrc[15:8] : wcrc[7:0];
                F_FB:    begin tx_kind = amk; tx_byte = 8'hfb; end
                F_DATA:  tx_byte = cmd[5];                   // filler D
                default: tx_byte = 8'h00;                    // the sync fields
            endcase
        end
    end
    assign tx_valid = (xs == X_WRITE && wi < dlast + 16'd3) || xs == X_FMT;

    // FORMAT's track (System 34, Figure 12 p. 3-56), field by field: the
    // index preamble, then per sector an ID field from the host's four
    // bytes and a data field of filler, then gap 4b until the index pulse.
    function automatic logic [15:0] seg_len(input fseg_t s, input logic [14:0] l,
                                            input logic [7:0] gpl, input logic dd);
        case (s)
            F_GAP4A: seg_len = dd ? 16'd80 : 16'd40;
            F_SYNC0, F_SYNC1, F_SYNC2: seg_len = dd ? 16'd12 : 16'd6;
            F_IAM, F_IDA1, F_DA1: seg_len = 16'd3;
            F_FC, F_FE, F_FB: seg_len = 16'd1;
            F_GAP1:  seg_len = dd ? 16'd50 : 16'd26;
            F_ID:    seg_len = 16'd4;
            F_GAP2:  seg_len = dd ? 16'd22 : 16'd11;
            F_IDCRC, F_DCRC: seg_len = 16'd2;
            F_DATA:  seg_len = {1'b0, l};
            F_GAP3:  seg_len = {8'd0, gpl};
            default: seg_len = 16'hffff;                  // gap 4b: until the index
        endcase
    endfunction

    // ---- the stepper: SEEK, RECALIBRATE, RELATIVE SEEK, implied seeks ----
    //
    // Overlapped seeks (pp. 3-57, 3-58): each drive with a seek in progress
    // gets one step per pass, its drive select output set for it ("only one
    // step pulse per drive selection", p. 3-73 note); a pass that stepped
    // anything is followed by the step rate time. Timing within the data
    // sheet's ranges (p. 3-69): DS set 12 us before DIR (t33 6..20 us),
    // DIR 1 us before STEP (t35 0.5..2 us), STEP high 3 us (t37 >= 2.5 us),
    // DIR held 10 us after it (t36).

    typedef enum logic [1:0] {SK_SEEK, SK_RECAL, SK_REL} skm_t;
    typedef enum logic [2:0] {S_IDLE, S_PICK, S_SEL, S_DEC, S_DIR, S_STP, S_HOLD, S_SRT} ss_t;
    ss_t        ss;
    logic [3:0] act, impl;
    skm_t       skm [4];
    logic [7:0] tgt [4];
    logic [8:0] scnt [4];
    logic [3:0] rdir, shd;
    logic [1:0] ptr, sds;
    logic       stepped, sk_own;
    logic [15:0] stmr;                     // oscillator periods
    logic [16:0] srt_tmr;                  // t5 periods
    logic       isk_done, isk_bad;
    logic [1:0] isk_ic;
    logic       isk_ec, isk_nr;

    // requests from the command sequencer
    logic       sk_go;
    skm_t       sk_mode;
    logic [1:0] sk_drv;
    logic [7:0] sk_tgt;
    logic       sk_in, sk_hd, sk_impl;

    // (16 - SRT) x 0.5 ms at 1 Mbit/s = 4000 t5 a unit (Table 11, p. 3-60;
    // the table's SRT column is printed one row low, doc/i82072.md)
    wire [16:0] srt_len = (17'd16 - {13'd0, srt}) * 17'd4000;

    // ---- outputs owned by the sequencer ------------------------------------

    logic [1:0] ex_ds;
    logic       hdsel_q, motor_q, hdl_q, mfm_q, dir_q, stp_q;
    logic       hut_on, moff_on;
    logic [19:0] hut_tmr;
    logic [5:0]  moff_n;

    // ---- sequencer ---------------------------------------------------------

    wire sis_now   = ph == PH_CMD && dat_wr && hold == 4'd0 && cmd_i == 4'd0 &&
                     decode(din[7], din[4:0]) == OP_SIS;
    wire host_push = (dat_wr || dma_wr) && ph == PH_EXEC && xfer_on && xdir;
    wire host_pop  = (dat_rd || dma_rd) && ph == PH_EXEC && xfer_on && !xdir;
    wire [7:0] host_byte = dma_wr ? dma_din : din;

    // serial side FIFO traffic, decided by the sequencer below
    logic s_push, s_pop;
    logic [7:0] s_byte;
    logic fifo_clr;

    always_ff @(posedge clk) begin
        if (irst) begin
            fwp <= 4'd0; frp <= 4'd0; fcnt <= 5'd0;
        end else if (fifo_clr) begin
            fwp <= 4'd0; frp <= 4'd0; fcnt <= 5'd0;
        end else begin
            logic pu, po;
            pu = (xdir ? host_push : s_push) && fcnt < depth;
            po = (xdir ? s_pop : host_pop) && fcnt != 5'd0;
            if (pu) begin
                fifo[fwp] <= xdir ? host_byte : s_byte;
                fwp <= fwp + 4'd1;
            end
            if (po)
                frp <= frp + 4'd1;
            fcnt <= fcnt + {4'd0, pu} - {4'd0, po};
        end
    end

    always_ff @(posedge clk) begin
        if (irst) begin
            rlatch <= 1'b0;
            wlatch <= 1'b0;
        end else begin
            rlatch <= xfer_on && !xdir && r_cond;
            wlatch <= xfer_on && xdir && w_cond && !(fcnt == depth);
        end
    end

    // the stepper
    always_ff @(posedge clk) begin
        if (rst)
            for (int i = 0; i < 4; i++) pcn[i] <= 8'd0;
        if (irst) begin
            ss <= S_IDLE; act <= 4'd0; impl <= 4'd0; ptr <= 2'd0; sds <= 2'd0;
            stepped <= 1'b0; sk_own <= 1'b0; stmr <= 16'd0; srt_tmr <= 17'd0;
            dir_q <= 1'b0; stp_q <= 1'b0; int_pend <= 4'd0; isk_done <= 1'b0;
            isk_bad <= 1'b0; isk_ic <= 2'd0; isk_ec <= 1'b0; isk_nr <= 1'b0;
            for (int i = 0; i < 4; i++) begin
                sst0[i] <= 8'd0; tgt[i] <= 8'd0; scnt[i] <= 9'd0; skm[i] <= SK_SEEK;
            end
            rdir <= 4'd0; shd <= 4'd0;
        end else begin
            isk_done <= 1'b0;
            if (stmr != 16'd0 && osc_en)
                stmr <= stmr - 16'd1;
            if (srt_tmr != 17'd0 && t5_en)
                srt_tmr <= srt_tmr - 17'd1;
            // a SENSE INTERRUPT STATUS takes the lowest pending drive
            if (sis_now)
                int_pend[sis_pick] <= 1'b0;
            if (sk_go) begin
                act[sk_drv]  <= 1'b1;
                impl[sk_drv] <= sk_impl;
                skm[sk_drv]  <= sk_mode;
                tgt[sk_drv]  <= sk_tgt;
                scnt[sk_drv] <= (sk_mode == SK_REL) ? {1'b0, sk_tgt} : 9'd0;
                rdir[sk_drv] <= sk_in;
                shd[sk_drv]  <= sk_hd;
                int_pend[sk_drv] <= 1'b0;
                if (sk_mode == SK_RECAL)
                    pcn[sk_drv] <= 8'd0;
            end
            case (ss)
                S_IDLE: if (|act) begin
                    ss      <= S_PICK;
                    ptr     <= 2'd0;
                    stepped <= 1'b0;
                    sk_own  <= 1'b1;
                end else
                    sk_own <= 1'b0;
                S_PICK: if (!act[ptr]) begin
                    if (ptr == 2'd3) ss <= S_SRT;
                    else ptr <= ptr + 2'd1;
                end else if (sds != ptr) begin
                    sds  <= ptr;
                    stmr <= 16'd288;           // 12 us
                    ss   <= S_SEL;
                end else
                    ss <= S_DEC;
                S_SEL: if (stmr == 16'd0) ss <= S_DEC;
                S_DEC: begin
                    logic fin, bad, ec_, nr_, d_;
                    fin = 1'b0; bad = 1'b0; ec_ = 1'b0; nr_ = 1'b0; d_ = 1'b0;
                    if (!rdy_s) begin
                        fin = 1'b1; bad = 1'b1; nr_ = 1'b1;
                    end else
                        case (skm[ptr])
                            SK_SEEK:
                                if (pcn[ptr] == tgt[ptr]) fin = 1'b1;
                                else d_ = tgt[ptr] > pcn[ptr];
                            SK_RECAL:
                                if (trk0_s) begin
                                    fin = 1'b1;
                                    pcn[ptr] <= 8'd0;
                                end else if (scnt[ptr] == 9'd256) begin
                                    fin = 1'b1; bad = 1'b1; ec_ = 1'b1;
                                    pcn[ptr] <= 8'd0;
                                end
                            default:
                                if (scnt[ptr] == 9'd0) fin = 1'b1;
                                else if (!rdir[ptr] && trk0_s) begin
                                    fin = 1'b1; bad = 1'b1; ec_ = 1'b1;
                                    pcn[ptr] <= 8'd0;
                                end else d_ = rdir[ptr];
                        endcase
                    if (fin) begin
                        act[ptr] <= 1'b0;
                        if (impl[ptr]) begin
                            isk_done <= 1'b1;
                            isk_bad  <= bad;
                            isk_ic   <= bad ? 2'b01 : 2'b00;
                            isk_ec   <= ec_;
                            isk_nr   <= nr_;
                        end else begin
                            int_pend[ptr] <= 1'b1;
                            sst0[ptr] <= {bad ? 2'b01 : 2'b00, 1'b1, ec_, nr_, shd[ptr], ptr};
                        end
                        ss <= (ptr == 2'd3) ? S_SRT : S_PICK;
                        ptr <= ptr + 2'd1;
                    end else begin
                        dir_q <= d_;
                        stmr  <= 16'd24;           // 1 us
                        ss    <= S_DIR;
                    end
                end
                S_DIR: if (stmr == 16'd0) begin
                    stp_q <= 1'b1;
                    stmr  <= 16'd72;               // 3 us
                    if (!stepped)
                        srt_tmr <= srt_len;
                    stepped <= 1'b1;
                    ss <= S_STP;
                end
                S_STP: if (stmr == 16'd0) begin
                    stp_q <= 1'b0;
                    stmr  <= 16'd240;              // 10 us
                    pcn[ptr] <= dir_q ? pcn[ptr] + 8'd1 : pcn[ptr] - 8'd1;
                    if (skm[ptr] == SK_RECAL)
                        scnt[ptr] <= scnt[ptr] + 9'd1;
                    else if (skm[ptr] == SK_REL)
                        scnt[ptr] <= scnt[ptr] - 9'd1;
                    ss <= S_HOLD;
                end
                S_HOLD: if (stmr == 16'd0) begin
                    if (ptr == 2'd3) ss <= S_SRT;
                    else begin
                        ptr <= ptr + 2'd1;
                        ss  <= S_PICK;
                    end
                end
                default: if (!stepped || srt_tmr == 17'd0) ss <= S_IDLE;   // S_SRT
            endcase
        end
    end

    // the sequencer proper
    always_ff @(posedge clk) begin
        sk_go    <= 1'b0;
        s_push   <= 1'b0;
        s_pop    <= 1'b0;
        fifo_clr <= 1'b0;
        if (irst) begin
            ph <= PH_CMD; op <= OP_INVALID; cmd_i <= 4'd0;
            res_i <= 4'd0; res_n <= 4'd0; hold <= 4'd0; res_int <= 1'b0;
            xs <= X_IDLE; xfer_on <= 1'b0; xdir <= 1'b0; xstop <= 1'b0; sflush <= 1'b0;
            busy <= 4'd0; ex_ds <= 2'd0; hdsel_q <= 1'b0; motor_q <= 1'b0; hdl_q <= 1'b0;
            mfm_q <= 1'b0; hut_on <= 1'b0; moff_on <= 1'b0; hut_tmr <= 20'd0; moff_n <= 6'd0;
            hsda <= 1'b0; moff <= 3'b110; mon <= 4'b0101; eis <= 1'b0; efifo <= 1'b0;
            poll <= 1'b1; fifothr <= 4'd0; pretrk <= 8'd0; sc_eot <= 8'd0;
            drv <= 2'd0; hds <= 1'b0; tc_seen <= 1'b0;
            fifo_clr <= 1'b1;
        end else begin
            if (hold != 4'd0 && osc_en)
                hold <= hold - 4'd1;
            if (xtmr != 20'd0 && t5_en)
                xtmr <= xtmr - 20'd1;

            // head unload (HUT, Table 11) and motor off (MOFF, p. 3-61)
            if (hut_on && t5_en) begin
                if (hut_tmr == 20'd0) begin
                    hdl_q  <= 1'b0;
                    hut_on <= 1'b0;
                end else
                    hut_tmr <= hut_tmr - 20'd1;
            end
            if (moff_on && idx_rise && busy == 4'd0 && ph == PH_CMD) begin
                if (moff_n + 6'd1 >= moff_cnt) begin
                    motor_q <= 1'b0;
                    moff_on <= 1'b0;
                end
                moff_n <= moff_n + 6'd1;
            end

            // ---- command phase ----
            if (ph == PH_CMD && dat_wr && hold == 4'd0) begin
                op_t o;
                o = (cmd_i == 4'd0) ? decode(din[7], din[4:0]) : op;
                cmd[cmd_i] <= din;
                hold <= 4'(HOLD);
                if (cmd_i == 4'd0) begin
                    op      <= o;
                    moff_on <= 1'b0;
                    hut_on  <= (o == OP_READ || o == OP_READDEL || o == OP_WRITE ||
                                o == OP_WRITEDEL || o == OP_READID || o == OP_FORMAT ||
                                    o == OP_READTRK)
                               ? 1'b0 : hut_on;
                end
                if (cmd_i + 4'd1 == cmd_len(o)) begin
                    cmd_i <= 4'd0;
                    case (o)
                        OP_SPECIFY: begin
                            srt <= cmd[1][7:4]; hut <= cmd[1][3:0];
                            hlt <= din[7:1];    nd  <= din[0];
                            moff_on <= motor_q && mon != 4'd0; moff_n <= 6'd0;
                        end
                        OP_CONFIG: begin
                            hsda <= cmd[1][7]; moff <= cmd[1][6:4]; mon <= cmd[1][3:0];
                            eis <= cmd[2][6]; efifo <= cmd[2][5]; poll <= cmd[2][4];
                            fifothr <= cmd[2][3:0]; pretrk <= din;
                            moff_on <= motor_q && cmd[1][3:0] != 4'd0; moff_n <= 6'd0;
                        end
                        OP_MOTOR: begin
                            motor_q <= din[7];
                            ex_ds   <= din[6:5];
                        end
                        OP_SEEK, OP_RSEEK, OP_RECAL: begin
                            sk_go   <= 1'b1;
                            sk_drv  <= (o == OP_RECAL) ? din[1:0] : cmd[1][1:0];
                            sk_hd   <= (o == OP_RECAL) ? 1'b0 : cmd[1][2];
                            sk_mode <= (o == OP_SEEK) ? SK_SEEK : (o == OP_RECAL) ? SK_RECAL : SK_REL;
                            sk_tgt  <= (o == OP_RECAL) ? 8'd0 : din;
                            sk_in   <= cmd[0][6];
                            sk_impl <= 1'b0;
                            busy[(o == OP_RECAL) ? din[1:0] : cmd[1][1:0]] <= 1'b1;
                            ex_ds   <= (o == OP_RECAL) ? din[1:0] : cmd[1][1:0];
                            if (o != OP_RECAL) hdsel_q <= cmd[1][2];
                            moff_on <= motor_q && mon != 4'd0; moff_n <= 6'd0;
                        end
                        OP_SIS: begin
                            // with nothing pending, an invalid command (p. 3-50)
                            ph <= PH_RES; res_i <= 4'd0;
                            if (int_pend == 4'd0) begin
                                res[0] <= 8'h80; res_n <= 4'd1;
                            end else begin
                                res[0] <= sst0[sis_pick];
                                res[1] <= pcn[sis_pick];
                                busy[sis_pick] <= 1'b0;
                                res_n <= 4'd2;
                            end
                        end
                        OP_DUMPREG: begin
                            ph <= PH_RES; res_i <= 4'd0; res_n <= 4'd10;
                            res[0] <= pcn[0]; res[1] <= pcn[1]; res[2] <= pcn[2]; res[3] <= pcn[3];
                            res[4] <= {srt, hut}; res[5] <= {hlt, nd}; res[6] <= sc_eot;
                            res[7] <= {hsda, moff, mon}; res[8] <= pretrk;
                            res[9] <= {1'b0, eis, efifo, poll, fifothr};
                        end
                        OP_INVALID: begin
                            ph <= PH_RES; res_i <= 4'd0; res_n <= 4'd1; res[0] <= 8'h80;
                        end
                        default: begin                  // execution phase
                            ph  <= PH_EXEC;
                            xs  <= (o == OP_SDS) ? X_SDS : X_SEL;
                        end
                    endcase
                end else
                    cmd_i <= cmd_i + 4'd1;
            end

            // ---- result phase ----
            if (ph == PH_RES && dat_rd && hold == 4'd0) begin
                res_int <= 1'b0;
                hold    <= 4'(HOLD);
                if (res_i + 4'd1 >= res_n) begin
                    ph <= PH_CMD;
                    res_i <= 4'd0;
                    moff_on <= motor_q && mon != 4'd0;
                    moff_n  <= 6'd0;
                end else
                    res_i <= res_i + 4'd1;
            end

            // ---- execution ----
            if (ph == PH_EXEC) begin
                if (xfer_on && tc_s)
                    tc_seen <= 1'b1;
                if (idx_rise && icnt != 6'd0)
                    icnt <= icnt - 6'd1;
                if (xfer_on && !xdir && fcnt == 5'd0 && !s_push)
                    sflush <= 1'b0;

                case (xs)
                    X_SDS: begin
                        // SENSE DRIVE STATUS (p. 3-59): select, wait the motor
                        // on delay unless MOT, then sample the drive
                        drv     <= c_ds;
                        ex_ds   <= c_ds;
                        hdsel_q <= c_hds;
                        hds     <= c_hds;
                        if (!cmd[1][7] && mon != 4'd0 && !motor_q) begin
                            motor_q <= 1'b1;
                            icnt    <= mon_cnt;
                        end else
                            icnt <= 6'd0;
                        xtmr <= 20'd16;
                        xs   <= X_MOTOR;
                    end
                    X_SEL: if (!sk_own && act == 4'd0) begin
                        drv     <= c_ds;
                        ex_ds   <= c_ds;
                        hdsel_q <= c_hds;
                        hds     <= c_hds;
                        cur_c   <= cmd[2]; cur_h <= cmd[3]; cur_r <= cmd[4]; cur_n <= cmd[5];
                        mfm_q   <= c_mfm;
                        {f_en, f_de, f_or, f_nd, f_nw, f_ma, f_cm, f_dd, f_wc, f_bc, f_md,
                         f_nr, f_ec, f_se} <= 14'd0;
                        f_ic    <= 2'b00;
                        tc_seen <= 1'b0; cm_stop <= 1'b0; skip <= 1'b0;
                        xstop   <= 1'b0; sflush <= 1'b0;
                        if (mon != 4'd0 && !motor_q) begin
                            motor_q <= 1'b1;
                            icnt    <= mon_cnt;
                        end else
                            icnt <= 6'd0;
                        xtmr <= 20'd16;
                        xs   <= X_MOTOR;
                    end
                    X_MOTOR: if (icnt == 6'd0 && xtmr == 20'd0) begin
                        if (op == OP_SDS) begin
                            ph <= PH_RES; res_i <= 4'd0; res_n <= 4'd1;
                            res[0] <= {1'b0, wp_s, rdy_s, trk0_s, 1'b1, hds, c_ds};
                            xs <= X_IDLE;
                        end else
                            xs <= X_RDY;
                    end
                    X_RDY: if (!rdy_s) begin
                        f_ic <= 2'b01; f_nr <= 1'b1;
                        xs   <= X_END;
                    end else if (eis && !is_fmt && !is_rid && cur_c != pcn[drv]) begin
                        sk_go   <= 1'b1;
                        sk_drv  <= drv;
                        sk_mode <= SK_SEEK;
                        sk_tgt  <= cur_c;
                        sk_hd   <= hds;
                        sk_in   <= 1'b0;
                        sk_impl <= 1'b1;
                        busy[drv] <= 1'b1;
                        xs      <= X_ISEEK;
                    end else
                        xs <= X_HLT;
                    X_ISEEK: if (isk_done) begin
                        busy[drv] <= 1'b0;
                        f_se <= 1'b1;
                        if (isk_bad) begin
                            f_ic <= isk_ic; f_ec <= isk_ec; f_nr <= isk_nr;
                            cur_c <= pcn[drv];
                            xs <= X_END;
                        end else
                            xs <= X_HLT;
                    end
                    X_HLT: begin
                        if (!hdl_q) begin
                            hdl_q <= 1'b1;
                            xtmr  <= ((hlt == 7'd0) ? 20'd128 : {13'd0, hlt}) * 20'd8000;
                        end
                        xs <= X_START;
                    end
                    X_START: if (xtmr == 20'd0) begin
                        if ((is_wr || is_fmt) && wp_s) begin
                            f_ic <= 2'b01; f_nw <= 1'b1;
                            xs   <= X_END;
                        end else begin
                            fifo_clr <= 1'b1;
                            xfer_on  <= !is_rid;
                            xdir     <= is_wr || is_fmt;
                            idx_n    <= 2'd0;
                            id_seen  <= 1'b0; wc_c <= 1'b0; bc_c <= 1'b0;
                            if (is_fmt) begin
                                sc_eot <= cmd[3];
                                xs <= X_FIDX;
                            end else begin
                                sc_eot <= c_eot;
                                xs <= is_rt ? X_RTIDX : X_FIND;
                            end
                        end
                    end

                    // ---- finding the sector ----
                    X_FIND, X_ID: begin
                        if (idx_rise)
                            idx_n <= idx_n + 2'd1;
                        if (idx_rise && idx_n == 2'd1) begin
                            // two index pulses: no such sector (p. 3-53)
                            f_ic <= 2'b01;
                            if (!id_seen)
                                f_ma <= 1'b1;
                            else begin
                                f_nd <= 1'b1;
                                f_wc <= wc_c && !eis;
                                f_bc <= bc_c && !eis;
                            end
                            xs <= X_DRAIN;
                        end else if (tc_seen && !is_rid) begin
                            xs <= X_DRAIN;              // the host has finished
                        end else if (xs == X_FIND) begin
                            if (ev_am && rx_byte == 8'hfe) begin
                                bcnt <= 15'd0;
                                xs   <= X_ID;
                            end
                        end else if (rx_en) begin
                            if (rx_fmam && rx_byte == 8'hfe)
                                bcnt <= 15'd0;              // a new ID mark in FM
                            else if (rx_mark || rx_fmam)
                                xs <= X_FIND;
                            else begin
                                bcnt <= bcnt + 15'd1;
                                case (bcnt[2:0])
                                    3'd0: id_c <= rx_byte;
                                    3'd1: id_h <= rx_byte;
                                    3'd2: id_r <= rx_byte;
                                    3'd3: id_n <= rx_byte;
                                    3'd4: ;
                                    default: begin
                                        // the ID field's CRC is in: judge it
                                        logic ok, match;
                                        ok    = crc_n == 16'h0000;
                                        match = id_c == cur_c && id_h == cur_h &&
                                                id_r == cur_r && id_n == cur_n;
                                        id_seen <= 1'b1;
                                        xs <= X_FIND;
                                        if (is_rt) begin
                                            // READ TRACK reads every data field in
                                            // turn whatever its ID says (p. 3-54):
                                            // a mismatch is ND, a bad ID CRC is DE,
                                            // neither stops it
                                            if (!ok) begin
                                                f_ic <= 2'b01; f_de <= 1'b1;
                                            end else if (!match) begin
                                                f_ic <= 2'b01; f_nd <= 1'b1;
                                            end
                                            bcnt <= 15'd0;
                                            xs   <= X_DAM;
                                        end else if (is_rid) begin
                                            if (ok) begin
                                                cur_c <= id_c; cur_h <= id_h;
                                                cur_r <= id_r; cur_n <= id_n;
                                                xs <= X_END;
                                            end
                                        end else if (match && !ok) begin
                                            f_ic <= 2'b01; f_de <= 1'b1;
                                            xs <= X_DRAIN;
                                        end else if (match) begin
                                            bcnt <= 15'd0;
                                            xs   <= is_wr ? X_GAP2 : X_DAM;
                                        end else if (ok && id_c != cur_c) begin
                                            wc_c <= 1'b1;
                                            if (id_c == 8'hff) bc_c <= 1'b1;
                                        end
                                    end
                                endcase
                            end
                        end
                    end

                    // ---- reading it ----
                    X_DAM: if (rx_en) begin
                        if (ev_am && (rx_byte == 8'hfb || rx_byte == 8'hf8)) begin
                            logic del;
                            del = rx_byte == 8'hf8;
                            bcnt    <= 15'd0;
                            skip    <= 1'b0;
                            if (!is_rt && del != (op == OP_READDEL)) begin
                                f_cm <= 1'b1;
                                if (c_sk) skip <= 1'b1;
                                else cm_stop <= 1'b1;
                            end
                            xs <= X_RDATA;
                        end else if (ev_am || bcnt == 15'(DAM_WIN)) begin
                            f_ic <= 2'b01; f_ma <= 1'b1; f_md <= 1'b1;
                            xs   <= X_DRAIN;
                        end else
                            bcnt <= bcnt + 15'd1;
                    end
                    X_RDATA: if (rx_en) begin
                        if (!skip && !xstop && !tc_seen && bcnt < xlen) begin
                            if (fcnt == 5'd16 || (efifo && fcnt != 5'd0)) begin
                                f_or  <= 1'b1;          // overrun (p. 3-38)
                                xstop <= 1'b1;
                            end else begin
                                s_push <= 1'b1;
                                s_byte <= rx_byte;
                                if (bcnt + 15'd1 == xlen) sflush <= 1'b1;
                            end
                        end
                        bcnt <= bcnt + 15'd1;
                        if (bcnt + 15'd1 == slen) begin
                            bcnt <= 15'd0;
                            xs   <= X_RCRC;
                        end
                    end
                    X_RCRC: if (rx_en) begin
                        bcnt <= bcnt + 15'd1;
                        if (bcnt[0]) begin
                            if (crc_n != 16'h0000 && !skip) begin
                                f_ic <= 2'b01; f_de <= 1'b1; f_dd <= 1'b1;
                                xs   <= is_rt ? X_NEXT : X_DRAIN;   // READ TRACK goes on
                            end else
                                xs <= X_NEXT;
                        end
                    end

                    // ---- writing it ----
                    X_GAP2: if (rx_en && !rx_mark) begin
                        // gap 2 is 22 bytes (Figure 12), 11 in FM (Figure 13):
                        // the data field's sync starts after it
                        bcnt <= bcnt + 15'd1;
                        if (bcnt == (mfm_q ? 15'd21 : 15'd10)) begin
                            wi <= 16'd0;
                            xs <= X_WRITE;
                        end
                    end
                    X_WRITE: if (tx_take) begin
                        wi <= wi + 16'd1;
                        // the CRC starts with the first A1 (MFM) or the data mark (FM)
                        if (wi == (mfm_q ? 16'd12 : wam))
                            wcrc <= crc_upd(16'hffff, tx_byte);
                        else if (wi > (mfm_q ? 16'd12 : wam) && wi < dlast)
                            wcrc <= crc_upd(wcrc, tx_byte);
                        if (wi > wam && wi < dlast && wi - wam - 16'd1 < {1'b0, xlen}) begin
                            if (fcnt != 5'd0)
                                s_pop <= 1'b1;
                            else if (!xstop && !tc_seen) begin
                                f_or  <= 1'b1;          // underrun (p. 3-38)
                                xstop <= 1'b1;
                            end
                        end
                        if (wi + 16'd1 == dlast + 16'd3)
                            xs <= X_WWAIT;
                    end
                    X_WWAIT: if (!tx_busy) begin
                        if (is_fmt) begin
                            f_ic <= f_or ? 2'b01 : 2'b00;
                            xs   <= X_END;
                        end else
                            xs <= X_NEXT;
                    end

                    // ---- the next sector, or the end ----
                    X_NEXT: begin
                        logic last;
                        last = cur_r == c_eot;
                        bcnt <= 15'd0;
                        if (!is_rt) idx_n <= 2'd0;
                        if (is_rt) begin
                            // READ TRACK: no multi-track, no end of cylinder; the
                            // sector numbers run on from R, and EOT sectors read
                            // end it, within the one revolution (p. 3-54)
                            cur_r <= cur_r + 8'd1;
                            rt_n  <= rt_n + 8'd1;
                            if (f_or || rt_n + 8'd1 == c_eot)     // (TC is seen by X_FIND)
                                xs <= X_DRAIN;
                            else
                                xs <= X_FIND;
                        end else if (!last)
                            cur_r <= cur_r + 8'd1;
                        else if (c_mt && !hds) begin
                            hds     <= 1'b1;
                            hdsel_q <= 1'b1;
                            cur_h   <= cur_h ^ 8'd1;
                            cur_r   <= 8'd1;
                        end else begin
                            cur_c <= cur_c + 8'd1;
                            cur_r <= 8'd1;
                            if (c_mt) cur_h <= cur_h ^ 8'd1;
                        end
                        if (is_rt) begin
                            // (set above)
                        end else if (f_or || cm_stop) begin
                            f_ic <= 2'b01;
                            xs   <= X_DRAIN;
                        end else if (tc_seen)
                            xs <= X_DRAIN;
                        else if (last && !(c_mt && !hds)) begin
                            f_en <= 1'b1;               // end of cylinder
                            xs   <= X_DRAIN;
                        end else
                            xs <= X_FIND;
                    end
                    X_DRAIN: begin
                        // reads give the host the FIFO's bytes before the
                        // result phase, unless TC ended the transfer (p. 3-38)
                        if (xdir || tc_seen || fcnt == 5'd0 || !xfer_on) begin
                            xtmr <= 20'd2;
                            xs   <= X_TCW;
                        end
                    end
                    X_TCW: if (xtmr == 20'd0) begin
                        // a TC that came with the last byte is taken: TC is
                        // at least two internal clocks wide (t28, p. 3-69)
                        if (f_en && tc_seen) begin
                            f_en <= 1'b0;
                            f_ic <= 2'b00;
                        end else if (f_en)
                            f_ic <= 2'b01;
                        xs <= X_END;
                    end

                    // ---- READ TRACK: from the index pulse (p. 3-54) ----
                    X_RTIDX: begin
                        if (tc_seen)
                            xs <= X_DRAIN;
                        else if (idx_rise) begin
                            idx_n <= 2'd1;              // the next pulse ends it
                            rt_n  <= 8'd0;
                            xs    <= X_FIND;
                        end
                    end

                    // ---- FORMAT ----
                    X_FIDX: if (idx_rise) begin
                        fseg <= F_GAP4A;
                        wi   <= 16'd0;
                        fsec <= 8'd0;
                        xs   <= X_FMT;
                    end
                    X_FMT: begin
                        // the next index pulse ends the command (p. 3-55)
                        if (idx_rise)
                            xs <= X_WWAIT;
                        else if (tx_take) begin
                            // CRCs run from the first A1 of each field
                            if ((fseg == F_IDA1 || fseg == F_DA1) && wi == 16'd0)
                                wcrc <= crc_upd(16'hffff, 8'ha1);
                            else if (!mfm_q && (fseg == F_FE || fseg == F_FB))
                                wcrc <= crc_upd(16'hffff, tx_byte);   // FM: from the mark
                            else if (fseg == F_IDA1 || fseg == F_FE || fseg == F_ID ||
                                     fseg == F_DA1 || fseg == F_FB || fseg == F_DATA)
                                wcrc <= crc_upd(wcrc, tx_byte);
                            if (fseg == F_ID) begin
                                fid[wi[1:0]] <= tx_byte;
                                if (fcnt != 5'd0)
                                    s_pop <= 1'b1;
                                else if (!xstop && !tc_seen) begin
                                    f_or  <= 1'b1;
                                    xstop <= 1'b1;
                                end
                            end
                            if (wi + 16'd1 >= seg_len(fseg, slen, cmd[4], mfm_q)) begin
                                wi <= 16'd0;
                                case (fseg)
                                    F_GAP1:  fseg <= (cmd[3] == 8'd0) ? F_GAP4B : F_SYNC1;
                                    F_GAP3:  fseg <= (fsec >= cmd[3]) ? F_GAP4B : F_SYNC1;
                                    F_DCRC: begin
                                        fsec <= fsec + 8'd1;
                                        fseg <= F_GAP3;
                                    end
                                    F_GAP4B: fseg <= F_GAP4B;
                                    // FM has no A1 marks and no C2 index marks
                                    F_SYNC0: fseg <= mfm_q ? F_IAM : F_FC;
                                    F_SYNC1: fseg <= mfm_q ? F_IDA1 : F_FE;
                                    F_SYNC2: fseg <= mfm_q ? F_DA1 : F_FB;
                                    default: fseg <= fseg_t'(fseg + 5'd1);
                                endcase
                            end else
                                wi <= wi + 16'd1;
                        end
                    end

                    X_END: begin
                        // the result phase of a data command (p. 3-40)
                        xfer_on  <= 1'b0;
                        fifo_clr <= 1'b1;
                        ph       <= PH_RES;
                        res_i    <= 4'd0;
                        res_n    <= 4'd7;
                        res_int  <= 1'b1;
                        res[0]   <= {f_ic, f_se, f_ec, f_nr, hds, drv};
                        res[1]   <= {f_en, 1'b0, f_de, f_or, 1'b0, f_nd, f_nw, f_ma};
                        res[2]   <= {1'b0, f_cm, f_dd, f_wc, 2'b00, f_bc, f_md};
                        res[3]   <= is_fmt ? fid[0] : cur_c;
                        res[4]   <= is_fmt ? fid[1] : cur_h;
                        res[5]   <= is_fmt ? fid[2] : cur_r;
                        res[6]   <= is_fmt ? fid[3] : cur_n;
                        hut_on   <= hdl_q;
                        hut_tmr  <= ((hut == 4'd0) ? 20'd16 : {16'd0, hut}) * 20'd64000;
                        xs       <= X_IDLE;
                    end
                    default: ;
                endcase
            end
        end
    end

    // ---- outputs ----------------------------------------------------------

    wire res_rqm = hold == 4'd0;
    logic [7:0] msr;
    always_comb begin
        if (irst)
            msr = 8'h00;
        else
            case (ph)
                PH_CMD:  msr = {res_rqm, 1'b0, 1'b0, cmd_i != 4'd0, busy};
                PH_RES:  msr = {res_rqm, 1'b1, 1'b0, 1'b1, busy};
                // NDM for the whole execution phase of a data transfer
                // command in non-DMA mode (p. 3-38)
                default: msr = {nd && req, !xdir, nd && xop, 1'b1, busy};
            endcase
    end

    assign dout     = a0 ? ((ph == PH_RES) ? res[res_i] : fifo_head) : msr;
    assign dout_oe  = cs && rd;
    assign dma_dout = fifo_head;
    assign drq      = !irst && !nd && req && !(dack && last_b);
    assign intr     = !irst && ((|int_pend) || res_int || (ph == PH_EXEC && nd && req));

    assign ds     = sk_own ? sds : ex_ds;
    assign hdsel  = hdsel_q;
    assign motor  = motor_q;
    assign hdl    = hdl_q;
    assign stp    = stp_q;
    assign dir    = dir_q;
    assign mfm    = mfm_q;
    assign vco_ld = epll ? (ph == PH_EXEC && !xdir && xs >= X_FIND && xs <= X_RCRC)
                         : (drate == 2'd1);

    wire unused = &{1'b0, dw, msr_rd};
endmodule

`default_nettype wire
