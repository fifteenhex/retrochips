// ncr53c710.sv - NCR 53C710 SCSI I/O processor: the register file, the
// SCRIPTS processor with its DMA engine, and the SCSI core in the
// initiator role.
//
// Sources: NCR 53C710/53C710-1 Data Manual, June 1992 (chapter 4 for the
// registers, chapter 5 for the instruction set) and the NCR 53C710
// Programmer's Guide, October 1990 (chapter 2, the machine language;
// appendix G, low-level mode). doc/ncr53c710.md has every fact with its
// page and the list of what is modelled where no document says.
//
// One clock. `sclk_en` is the chip's SCLK: the SCSI core clock is SCLK
// divided by DCNTL CF (1, 1.5, 2 or 3) and every SCSI delay and the
// 250 ms timer count it. `bclk_en` is BCLK, which only the DMA
// watchdog (DWT, units of 16 BCLK) counts. The SCRIPTS processor, the
// DMA engine and the register port act on any clock.
//
// Host side, as AGENTS.md says a bus master's core should have it:
//   * the slave port is the register file by longword: `cs` for one clock
//     is one access to longword `a` (A5..A2) on byte lanes `be`, lane k
//     being D(8k+7..8k). A register always sits on the same lane (data
//     manual p. 2-6): lane k of longword n is the register whose
//     little-endian address is 4n+k. Which lane an A1..A0/SIZ access
//     selects is BIG_LIT/'s business and the bus layer's.
//   * the memory port is one transfer per request: `mreq` is held with
//     `maddr`, `msiz` (SIZ: 00 long, 01 byte, 10 word), `mwr` and
//     `mwdata` until the board answers with `mack` (done; `mrdata` valid
//     on a read) or `merr` (bus fault: BERR/ or TEA/). The data is on the
//     lanes the bus puts it on: with `big_lit` (BIG_LIT/ high) the byte
//     at an address with A1..A0 = 0 is on D31..24, else on D7..0 (p. 2-7).
//     `mself` with `mack` says the board's decode selected this chip (its
//     CS/) for its own cycle: the access then reads or writes the chip's
//     own registers (p. 5-17), and `mrdata` is ignored.
//
// SCSI pins: `*_n` inputs are line levels (0 = asserted); `*_pull` = 1
// asserts the line (open drain, single-ended mode). The board owns the
// wired-OR.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module ncr53c710 #(
    // The 250 ms timer (selection, byte to byte, wait disconnect) in SCSI
    // core clocks. 6250000 is 250 ms at 25 MHz, the fastest core clock the
    // DCNTL CF table allows (p. 4-34). A testbench shortens it.
    parameter int unsigned STO_TICKS = 6250000,
    // CTEST8 bits 7-4. The data manual applies to "revision level 1".
    parameter logic [3:0]  REVISION  = 4'h1
) (
    input  var logic        clk,
    input  var logic        rst,        // RESET/ asserted
    input  var logic        sclk_en,    // SCLK
    input  var logic        bclk_en,    // BCLK (watchdog only)
    input  var logic        big_lit,    // BIG_LIT/: 1 = big endian

    // slave port: the register file
    input  var logic        cs,
    input  var logic        rw,         // 1 = read
    input  var logic [3:0]  a,          // longword: A5..A2
    input  var logic [3:0]  be,         // byte lanes
    input  var logic [31:0] din,
    output var logic [31:0] dout,
    output var logic        dout_oe,

    // master port: memory
    output var logic        mreq,
    output var logic        mwr,
    output var logic [31:0] maddr,
    output var logic [1:0]  msiz,
    output var logic [31:0] mwdata,
    output var logic        mfetch,     // FETCH/ asserted
    input  var logic [31:0] mrdata,
    input  var logic        mack,
    input  var logic        merr,
    input  var logic        mself,

    output var logic        irq,        // IRQ/ asserted
    input  var logic        abrt_n,     // DP3_ABRT/ (ABRT/ when SCNTL0 EPG)
    output var logic [2:0]  fc,         // FC2..FC0 driven while master
    output var logic [1:0]  sc,         // SC1..SC0
    output var logic        ups0,       // UPS0/TT0 value (DMODE U0)
    output var logic        tt1,        // TT1 value (inverted CTEST7 TT1)
    output var logic        zmode,      // CTEST4 ZMOD: every output floats
    output var logic        muxmode,    // CTEST4 MUX
    output var logic        ea,         // DCNTL EA: STERM/-TA/ is bidirectional

    // SCSI bus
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
    // differential transceiver direction (CTEST7 DIFF; p. 2-10)
    output var logic [7:0]  sdir,
    output var logic        sdirp,
    output var logic        bsydir,
    output var logic        seldir,
    output var logic        rstdir,
    output var logic        igs,
    output var logic        tgs
);

    // ---- SCSI inputs, asserted = 1 ----------------------------------------

    localparam int NIN = 18;
    wire  [NIN-1:0] pin_raw = ~{dbp_n, db_n, bsy_n, sel_n, atn_n, req_n,
                                ack_n, cd_n, io_n, msg_n, rst_n};
    logic [NIN-1:0] pin;
    for (genvar i = 0; i < NIN; i++) begin : g_sync
        rc_sync u (.clk, .rst, .tick(1'b1), .pin(pin_raw[i]),
                   .level(), .now(pin[i]), .rise(), .fall());
    end
    wire       s_dbp = pin[17];
    wire [7:0] s_db  = pin[16:9];
    wire       s_bsy = pin[8];
    wire       s_sel = pin[7];
    wire       s_atn = pin[6];
    wire       s_req = pin[5];
    wire       s_ack = pin[4];
    wire       s_cd  = pin[3];
    wire       s_io  = pin[2];
    wire       s_msg = pin[1];
    wire       s_rst = pin[0];
    wire [2:0] s_ph  = {s_msg, s_cd, s_io};

    localparam logic [2:0] PH_MOUT = 3'd6, PH_MIN = 3'd7;   // MSG, C/D, I/O

    // SCSI delays in SCSI core clocks, chosen so that each is at least the
    // SCSI-2 minimum at a 25 MHz core clock (40 ns), the fastest DCNTL
    // allows. The chip's own counts are not documented (doc: unverified).
    localparam int unsigned T_BUSFREE = 20;  // bus free delay, 800 ns
    localparam int unsigned T_ARB     = 60;  // arbitration delay, 2.4 us
    localparam int unsigned T_CLRSET  = 30;  // bus clear + bus settle, 1.2 us (p. 4-4)
    localparam int unsigned T_DESKEW2 = 3;   // two deskew delays, 90 ns
    localparam int unsigned T_SETUP   = 2;   // deskew + cable skew, 55 ns
    localparam int unsigned T_SETTLE  = 10;  // bus settle, 400 ns

    // ---- registers --------------------------------------------------------

    logic [7:0]  scntl0, scntl1, sdid, sien, scid, sxfer, sodl, socl;
    logic [7:0]  sfbr, sidl, dmode, dien, dwt, dcntl, ctest4, ctest7, lcrc;
    logic [1:0]  sscf;
    logic        con;
    logic [5:0]  dstat_v, dstat_p;      // DSTAT bits 5..0, visible and stacked
    logic [7:0]  sstat0_v, sstat0_p;
    logic        ilf, olf, aip, loa, woa, sdp_l;
    logic [2:0]  ph_l;                  // SSTAT2 phase latched on REQ
    logic [31:0] dsa, temp, dnad, dsp, dsps, scratch, adder;
    logic [23:0] dbc;
    logic [7:0]  dcmd;
    logic [4:0]  ctest0_rw;             // CTEST0 bits 6..2
    logic        ddir;                  // CTEST0 DDIR: 1 = SCSI to host
    logic        masr, eop_i, dreq_i, dack_i;
    logic        dfp_l;                 // CTEST2 DFP
    logic [6:0]  dfifo;                 // byte offset counter
    logic        i_abrt, i_rst, sigp;   // ISTAT
    logic        flf, fm, sm;           // CTEST8
    logic        carry;
    logic        irq_l;

    wire trg   = scntl0[0];
    wire epc   = scntl0[3];
    wire epg   = scntl0[2];
    wire aap   = scntl0[1];
    wire adb   = scntl1[6];
    wire esr   = scntl1[5];
    wire aesp  = scntl1[2];
    wire dhp   = sxfer[7];
    wire btd   = ctest0_rw[4];          // CTEST0 bit 6
    wire hsc   = ctest0_rw[1];          // CTEST0 bit 3
    wire zmod  = ctest4[6];
    wire szm   = ctest4[5];
    wire slbe  = ctest4[4];
    wire notime = ctest7[4];
    wire diff  = ctest7[0];
    wire man   = dmode[0];
    wire fam   = dmode[2];
    wire pd    = dmode[3];
    wire ssm   = dcntl[4];
    wire llm   = dcntl[3];
    wire com   = dcntl[0];

    // ---- interrupt status ----------------------------------------------
    //
    // SSTAT0: 7 MA, 6 FCMP, 5 STO, 4 SEL, 3 SGE, 2 UDC, 1 RST, 0 PAR.
    // FCMP and SEL are the non-fatal ones: masked in SIEN they set
    // neither SIP nor stop SCRIPTS (p. 4-8). Every DSTAT interrupt is
    // fatal (p. 4-33).
    localparam logic [7:0] S_MA = 8'h80, S_FCMP = 8'h40, S_STO = 8'h20,
                           S_SEL = 8'h10, S_SGE = 8'h08, S_UDC = 8'h04,
                           S_RST = 8'h02, S_PAR = 8'h01;
    localparam logic [5:0] D_BF = 6'h20, D_ABRT = 6'h10, D_SSI = 6'h08,
                           D_SIR = 6'h04, D_WTD = 6'h02, D_IID = 6'h01;
    wire [7:0] sip_mask = 8'hAF | (sien & 8'h50);
    wire       sip = |(sstat0_v & sip_mask);
    wire       dip = |dstat_v;

    // ---- DMA FIFO: 64 bytes ---------------------------------------------

    logic [7:0] fifo [64];
    logic [5:0] fhead, ftail;
    logic [6:0] fcnt;
    // The diagnostic side of the FIFOs (CTEST3, CTEST4, CTEST6 as the
    // data manual describes them, pp. 4-20 to 4-24): the 8-byte SCSI
    // synchronous FIFO, loaded through SODL while CTEST4 SFWR is set and
    // unloaded by reading CTEST3; and the four byte lanes of the DMA FIFO,
    // 16 deep, reached through CTEST6 while CTEST4 FBL2 selects a lane.
    // Both carry a parity bit (CTEST7 DFP into a lane; computed for the SCSI
    // FIFO). The data path never uses them: a transfer here goes through
    // the 64-byte FIFO above, so these are what a diagnostic sees.
    logic [8:0] sfifo [8];
    logic [3:0] sfcnt;
    logic       sfp_l;                  // CTEST2 SFP
    logic [8:0] lanef [4][16];
    logic [4:0] lcnt [4];
    wire        lane_mode = ctest4[2];
    wire [1:0]  lane_sel  = ctest4[1:0];
    wire        lane_dfe  = (lcnt[0] == 5'd0) && (lcnt[1] == 5'd0) &&
                            (lcnt[2] == 5'd0) && (lcnt[3] == 5'd0);
    wire        dfe   = lane_mode ? lane_dfe : (fcnt == 7'd0);
    wire [6:0]  froom = 7'd64 - fcnt;

    // ---- SCSI core clock: SCLK / CF ---------------------------------------

    logic [1:0] cdiv;
    logic       cclk;
    always_comb begin
        unique case (dcntl[7:6])
            2'b01:   cclk = sclk_en && (cdiv != 2'd2);   // SCLK/1.5
            2'b00:   cclk = sclk_en && (cdiv[0] == 1'b0); // SCLK/2
            2'b11:   cclk = sclk_en && (cdiv == 2'd0);   // SCLK/3
            default: cclk = sclk_en;                     // SCLK/1
        endcase
        if (hsc)
            cclk = 1'b0;
    end

    // ---- the SCSI sequencer -----------------------------------------------

    typedef enum logic [3:0] {
        Q_IDLE, Q_FREE, Q_ARB, Q_WON, Q_SELID, Q_SELWAIT, Q_SELREL,
        Q_RSP, Q_RESEL, Q_SELD, Q_CONN
    } qst_t;
    typedef enum logic [2:0] {
        X_IDLE, X_TXD, X_TXW, X_RXW
    } xst_t;

    qst_t        qs;
    xst_t        xs;
    logic [7:0]  qdly;
    logic        q_bsy, q_sel, q_den;
    logic [7:0]  q_db;
    logic        q_full;          // full arbitration and selection, not simple
    logic        q_atn;           // select with ATN
    logic        q_scripts;       // started by a SCRIPTS SELECT/RESELECT
    logic        q_sel_resel;     // we are being reselected (else selected)
    logic        q_bsy_gone;
    logic        x_ack, x_den;
    logic [7:0]  x_dly;
    logic        req_q, req_unserv;
    logic        disc_ok;
    logic [3:0]  free_cnt;
    logic [23:0] sto_cnt;
    logic        rst_q;

    // block move transfer, set up by the SCRIPTS processor
    logic        x_go, x_rx, x_halt;
    logic [2:0]  x_ph;
    logic [23:0] x_rem;
    logic        x_first, x_par, x_mm;

    // ---- the SCRIPTS processor -------------------------------------------

    typedef enum logic [4:0] {
        P_IDLE, P_FETCH, P_DECODE, P_TIF, P_INDF, P_BM_PH, P_BM_RUN,
        P_IO_TIF, P_IO_GO, P_IO_SEL, P_IO_WAIT, P_IO_WDISC, P_TC_WAIT, P_TC,
        P_RW, P_MM_RD, P_MM_WR, P_END, P_FLUSH
    } pst_t;
    pst_t        ps;
    logic [1:0]  fidx;
    logic        bm_ti_second;
    logic        m_req, m_wr, m_fetch;
    logic [31:0] m_addr, m_wdata;
    logic [1:0]  m_siz;
    logic [7:0]  wd_cnt;
    logic [3:0]  wd_sub;

    // ---- helpers --------------------------------------------------------

    // the lane a byte address uses on the data bus
    function automatic logic [1:0] lane_of(input logic [1:0] ad, input logic big);
        lane_of = big ? ~ad : ad;
    endfunction
    // SIZ code and byte count of the transfer the alignment rules pick
    // (p. 2-7, p. 2-8): a byte to reach a word boundary, a word to reach a
    // longword one, then longwords while four or more bytes remain, then a
    // word for 3 or 2, a byte for 1.
    function automatic logic [2:0] xfer_n(input logic [1:0] ad, input logic [23:0] n);
        if (ad[0])
            xfer_n = 3'd1;
        else if (ad[1])
            xfer_n = (n >= 24'd2) ? 3'd2 : 3'd1;
        else if (n >= 24'd4)
            xfer_n = 3'd4;
        else if (n >= 24'd2)
            xfer_n = 3'd2;
        else
            xfer_n = 3'd1;
    endfunction
    function automatic logic [1:0] siz_of(input logic [2:0] n);
        unique case (n)
            3'd1:    siz_of = 2'b01;
            3'd2:    siz_of = 2'b10;
            default: siz_of = 2'b00;
        endcase
    endfunction
    // lanes an access of SIZ s at address ad uses
    function automatic logic [3:0] lanes_of(input logic [1:0] ad, input logic [1:0] s,
                                            input logic big);
        logic [3:0] l;
        l = 4'b0000;
        unique case (s)
            2'b01: l[lane_of(ad, big)] = 1'b1;
            2'b10: begin
                l[lane_of(ad, big)] = 1'b1;
                l[lane_of(ad + 2'd1, big)] = 1'b1;
            end
            default: l = 4'b1111;
        endcase
        lanes_of = l;
    endfunction
    function automatic logic [31:0] sext24(input logic [23:0] v);
        sext24 = {{8{v[23]}}, v};
    endfunction

    // the highest ID in SCID: the one the chip arbitrates with (p. 4-8)
    function automatic logic [7:0] top_id(input logic [7:0] ids);
        logic [7:0] r;
        r = 8'h00;
        for (int i = 0; i < 8; i++)
            if (ids[i]) r = 8'(1 << i);
        top_id = r;
    endfunction

    // ---- register reads (little-endian byte address) -----------------------

    wire [7:0] sbcl_live = {s_req, s_ack, s_bsy, s_sel, s_atn, s_msg, s_cd, s_io};

    function automatic logic [7:0] rreg(input logic [5:0] ad);
        unique case (ad)
            6'h00: rreg = scntl0;
            6'h01: rreg = {scntl1[7:5], con, scntl1[3:2], 2'b00};
            6'h02: rreg = sdid;
            6'h03: rreg = sien;
            6'h04: rreg = scid;
            6'h05: rreg = sxfer;
            6'h06: rreg = sodl;
            6'h07: rreg = socl;
            6'h08: rreg = sfbr;
            6'h09: rreg = sidl;
            // SBDL: with SLBE the chip's own SODL is on the lines it reads
            // back, which is how a loopback test sees its data with the
            // pads in high impedance (CTEST4 SZM). UNVERIFIED: 167Bug's NCR
            // LPBK writes SODL and reads SBDL with nothing else set.
            6'h0A: rreg = slbe ? (s_db | sodl) : s_db;
            6'h0B: rreg = sbcl_live;
            6'h0C: rreg = {dfe, 1'b0, dstat_v};
            6'h0D: rreg = sstat0_v;
            6'h0E: rreg = {ilf, 1'b0, olf, aip, loa, woa, s_rst, s_dbp};
            6'h0F: rreg = {sfcnt, sdp_l, ph_l};
            6'h10: rreg = dsa[7:0];
            6'h11: rreg = dsa[15:8];
            6'h12: rreg = dsa[23:16];
            6'h13: rreg = dsa[31:24];
            6'h14: rreg = {1'b0, ctest0_rw, 1'b0, ddir};
            6'h15: rreg = lane_mode
                              ? {lcnt[3] == 5'd0, lcnt[2] == 5'd0, lcnt[1] == 5'd0, lcnt[0] == 5'd0,
                                 lcnt[3] == 5'd16, lcnt[2] == 5'd16, lcnt[1] == 5'd16, lcnt[0] == 5'd16}
                              : {dfe ? 4'hF : 4'h0, (fcnt == 7'd64) ? 4'hF : 4'h0};
            6'h16: rreg = {1'b0, sigp, !trg, sfp_l, dfp_l, eop_i, dreq_i, !dack_i};
            6'h17: rreg = sfcnt != 4'd0 ? sfifo[0][7:0] : 8'h00;
            6'h18: rreg = ctest4;
            6'h19: rreg = {3'b000, masr, 4'b0000};
            6'h1A: rreg = lane_mode ? lanef[lane_sel][0][7:0] : fifo[fhead];
            6'h1B: rreg = ctest7;
            6'h1C: rreg = temp[7:0];
            6'h1D: rreg = temp[15:8];
            6'h1E: rreg = temp[23:16];
            6'h1F: rreg = temp[31:24];
            6'h20: rreg = {1'b0, dfifo};
            6'h21: rreg = {i_abrt, i_rst, sigp, 1'b0, con, 1'b0, sip, dip};
            6'h22: rreg = {REVISION, flf, 1'b0, fm, sm};
            6'h23: rreg = lcrc;
            6'h24: rreg = dbc[7:0];
            6'h25: rreg = dbc[15:8];
            6'h26: rreg = dbc[23:16];
            6'h27: rreg = dcmd;
            6'h28: rreg = dnad[7:0];
            6'h29: rreg = dnad[15:8];
            6'h2A: rreg = dnad[23:16];
            6'h2B: rreg = dnad[31:24];
            6'h2C: rreg = dsp[7:0];
            6'h2D: rreg = dsp[15:8];
            6'h2E: rreg = dsp[23:16];
            6'h2F: rreg = dsp[31:24];
            6'h30: rreg = dsps[7:0];
            6'h31: rreg = dsps[15:8];
            6'h32: rreg = dsps[23:16];
            6'h33: rreg = dsps[31:24];
            6'h34: rreg = scratch[7:0];
            6'h35: rreg = scratch[15:8];
            6'h36: rreg = scratch[23:16];
            6'h37: rreg = scratch[31:24];
            6'h38: rreg = dmode;
            6'h39: rreg = dien;
            6'h3A: rreg = dwt;
            6'h3B: rreg = {dcntl[7:3], 1'b0, dcntl[1:0]};
            6'h3C: rreg = adder[7:0];
            6'h3D: rreg = adder[15:8];
            6'h3E: rreg = adder[23:16];
            default: rreg = adder[31:24];
        endcase
    endfunction

    function automatic logic [31:0] rlong(input logic [3:0] la);
        rlong = {rreg({la, 2'd3}), rreg({la, 2'd2}), rreg({la, 2'd1}), rreg({la, 2'd0})};
    endfunction

    assign dout    = rlong(a);
    assign dout_oe = cs && rw && !zmod;

    // ---- the register access of this clock ---------------------------------
    //
    // At most one source: the CPU (slave port), the chip's own master cycle
    // when the board says it selected the chip (`mself`), or a SCRIPTS
    // read/write instruction (which waits for a clock without `cs`).

    wire        self_acc = m_req && mack && mself;
    wire [3:0]  self_be  = lanes_of(m_addr[1:0], m_siz, big_lit);
    wire [31:0] self_rd  = rlong(m_addr[5:2]);

    // a SCRIPTS read/write instruction (p. 5-10): the operands, the result
    // and where it goes, written on the clock it executes
    logic [7:0]  rw_op0, rw_res;
    logic [8:0]  rw_sum;
    logic [5:0]  rw_ad;
    always_comb begin
        rw_op0 = (dcmd[5:3] == 3'd5) ? sfbr : rreg(dbc[21:16]);
        rw_sum = {1'b0, rw_op0} + {1'b0, dbc[15:8]} + {8'd0, dcmd[0] && carry};
        unique case (dcmd[2:1])
            2'd0:    rw_res = dbc[15:8];
            2'd1:    rw_res = rw_op0 | dbc[15:8];
            2'd2:    rw_res = rw_op0 & dbc[15:8];
            default: rw_res = rw_sum[7:0];
        endcase
        rw_ad = (dcmd[5:3] == 3'd6) ? 6'h08 : dbc[21:16];
    end

    logic        w_en, r_en, w_scr;
    logic [3:0]  w_a, w_be;
    logic [31:0] w_d;
    always_comb begin
        w_en = 1'b0; r_en = 1'b0; w_scr = 1'b0;
        w_a = a; w_be = be; w_d = din;
        if (cs) begin
            w_en = !rw;
            r_en = rw;
        end else if (self_acc) begin
            w_en = m_wr;
            r_en = !m_wr;
            w_a = m_addr[5:2];
            w_be = self_be;
            w_d = m_wdata;
        end else if (ps == P_RW) begin
            w_en = 1'b1;
            w_scr = 1'b1;
            w_a = rw_ad[5:2];
            w_be = 4'(1 << rw_ad[1:0]);
            w_d = {4{rw_res}};
        end
    end

    // ---- outputs ----------------------------------------------------------

    wire init_ok = !trg || slbe;
    wire tgt_ok  = trg || slbe;
    wire adb_drive = adb && (trg ? socl[0] : !s_io);
    wire [7:0] o_db  = q_den ? q_db : sodl;
    wire       o_den = q_den || x_den || adb_drive;
    wire       o_bsy = q_bsy || socl[5];
    wire       o_sel = q_sel || socl[4];
    wire       o_atn = init_ok && socl[3];
    wire       o_ack = init_ok && (x_ack || socl[6]);
    wire       o_req = tgt_ok && socl[7];
    wire       o_rst = scntl1[3];
    wire       sout  = !szm && !zmod;
    wire       o_par = ~^o_db ^ aesp;    // odd parity, or even with AESP

    assign db_pull  = (sout && o_den) ? o_db : 8'h00;
    assign dbp_pull = sout && o_den && o_par;
    assign bsy_pull = sout && o_bsy;
    assign sel_pull = sout && o_sel;
    assign atn_pull = sout && o_atn;
    assign ack_pull = sout && o_ack;
    assign req_pull = sout && o_req;
    assign msg_pull = sout && tgt_ok && socl[2];
    assign cd_pull  = sout && tgt_ok && socl[1];
    assign io_pull  = sout && tgt_ok && socl[0];
    assign rst_pull = sout && o_rst;

    // Direction lines: high while the chip drives the group (p. 2-10). The
    // polarity is not in the documents (doc: unverified).
    assign sdir   = (diff && o_den) ? 8'hFF : 8'h00;
    assign sdirp  = diff && o_den;
    assign bsydir = diff && o_bsy;
    assign seldir = diff && o_sel;
    assign rstdir = diff && o_rst;
    assign igs    = diff && init_ok && (o_atn || o_ack);
    assign tgs    = diff && tgt_ok && (o_req || (socl[2:0] != 3'b000));

    assign irq     = irq_l && !zmod;
    assign mreq    = m_req;
    assign mwr     = m_wr;
    assign maddr   = m_addr;
    assign msiz    = m_siz;
    assign mwdata  = m_wdata;
    assign mfetch  = m_req && m_fetch;
    assign fc      = {dmode[5:4], !(pd && m_fetch)};
    assign sc      = {ctest7[6], sm ? m_req : ctest7[5]};
    assign ups0    = dmode[1];
    assign tt1     = !ctest7[1];
    assign zmode   = zmod;
    assign muxmode = ctest4[7];
    assign ea      = dcntl[5];

    // ---- the memory access of the SCRIPTS processor ------------------------

    wire        wd_fire = m_req && (dwt != 8'd0) && (wd_cnt == 8'd0);
    wire        m_done  = m_req && mack;
    wire        m_fault = m_req && !mack && (merr || wd_fire);
    wire [31:0] m_rd    = mself ? self_rd : mrdata;

    // bytes of a read in address order
    function automatic logic [7:0] rbyte(input logic [31:0] d, input logic [1:0] ad,
                                         input logic [1:0] k, input logic big);
        logic [1:0] l;
        l = lane_of(ad + k, big);
        rbyte = d[8 * l +: 8];
    endfunction

    // ---- the transfer that block moves and memory moves pick ----------------

    wire [2:0]  bm_n_rd  = xfer_n(dnad[1:0], dbc);

    // ---- decode of the instruction in DCMD/DBC -------------------------------

    wire [1:0] itype   = dcmd[7:6];
    wire [2:0] iopc    = dcmd[5:3];
    wire [2:0] iph     = dcmd[2:0];
    wire       bm_ind  = dcmd[5];
    wire       bm_ti   = dcmd[4];
    wire       bm_op   = dcmd[3];
    wire       io_rel  = dcmd[2];
    wire       io_ti   = dcmd[1];
    wire       io_atn  = dcmd[0];
    wire       tc_rel  = dbc[23];
    wire       tc_cy   = dbc[21];
    wire       tc_tf   = dbc[19];
    wire       tc_cd   = dbc[18];
    wire       tc_cp   = dbc[17];
    wire       tc_wait = dbc[16];

    // the transfer control condition (p. 5-15): every enabled compare
    // true to jump on true; every enabled compare false to jump on false;
    // no compare and "if false" is a no-op.
    wire       cmp_ph  = trg ? s_atn : (ph_l == iph);
    wire       cmp_dat = ((sfbr ^ dbc[7:0]) & ~dbc[15:8]) == 8'h00;
    wire       any_cmp = tc_cp || tc_cd || tc_cy;
    wire       all_t   = (!tc_cp || cmp_ph) && (!tc_cd || cmp_dat) && (!tc_cy || carry);
    wire       all_f   = (!tc_cp || !cmp_ph) && (!tc_cd || !cmp_dat) && (!tc_cy || !carry);
    wire       tc_take = tc_tf ? all_t : (any_cmp && all_f);

    // ---- the clock --------------------------------------------------------

    wire abort_c = i_abrt || (epg && !abrt_n);
    wire soft_rst = i_rst;
    wire rst_any = rst || soft_rst;

    always_ff @(posedge clk) begin
        logic [7:0]  ev_s;
        logic [5:0]  ev_d;
        logic [5:0]  ad;
        logic [7:0]  d;
        logic        start, ll_start, clf, ll_atn;
        logic [1:0]  ll_mode;
        logic        rd_dstat, rd_sstat0;
        logic [7:0]  sv;
        logic [5:0]  dv;
        logic [7:0]  sp;
        logic [5:0]  dp;
        logic        seld_ev, resel_ev;
        logic        sto_ev;
        // FIFO operations of this clock
        logic [2:0]  push_n, pop_n;
        logic [7:0]  pb [4];
        logic [6:0]  fcnt_n;
        logic [31:0] tgt;
        logic [2:0]  n;
        logic        sip_n, dip_n;

        ev_s = 8'h00; ev_d = 6'h00;
        start = 1'b0; ll_start = 1'b0; clf = 1'b0; ll_atn = 1'b0; ll_mode = 2'b00; rd_dstat = 1'b0; rd_sstat0 = 1'b0;
        seld_ev = 1'b0; resel_ev = 1'b0;
        sto_ev = 1'b0;
        push_n = 3'd0; pop_n = 3'd0;
        for (int k = 0; k < 4; k++) pb[k] = 8'h00;

        // SCSI core clock divider
        if (sclk_en)
            cdiv <= (cdiv == 2'd2) ? 2'd0 : cdiv + 2'd1;

        // ---- register writes ----
        if (w_en) begin
            for (int k = 0; k < 4; k++) begin
                if (w_be[k]) begin
                    ad = {w_a, 2'(k)};
                    d = w_d[8 * k +: 8];
                    unique case (ad)
                        6'h00: begin
                            scntl0 <= d;
                            if (d[5] && llm) begin
                                ll_start = 1'b1;
                                ll_mode = d[7:6];
                                ll_atn = d[4];
                            end
                        end
                        6'h01: begin
                            scntl1 <= {d[7:5], 1'b0, d[3:2], 2'b00};
                            con <= d[4];
                        end
                        6'h02: sdid <= d;
                        6'h03: sien <= d;
                        6'h04: scid <= d;
                        6'h05: sxfer <= d;
                        6'h06: if (ctest4[3]) begin
                            // SFWR: the byte goes into the SCSI FIFO, odd
                            // parity, or even with SCNTL1 AESP (p. 4-22)
                            if (sfcnt != 4'd8) begin
                                sfifo[sfcnt[2:0]] <= {aesp ? ^d : ~^d, d};
                                sfcnt <= sfcnt + 4'd1;
                            end
                        end else sodl <= d;
                        6'h07: socl <= d;
                        // not writable by the CPU or a memory move (p. 4-12)
                        6'h08: if (w_scr) sfbr <= d;
                        6'h0B: sscf <= d[1:0];
                        6'h10: dsa[7:0] <= d;
                        6'h11: dsa[15:8] <= d;
                        6'h12: dsa[23:16] <= d;
                        6'h13: dsa[31:24] <= d;
                        6'h14: ctest0_rw <= d[6:2];
                        6'h18: ctest4 <= d;
                        6'h19: begin
                            masr <= d[4];
                            if (d[3]) ddir <= d[4] ? 1'b1 : 1'b0;
                            if (d[2]) eop_i <= d[4];
                            if (d[1]) dreq_i <= d[4];
                            if (d[0]) dack_i <= d[4];
                            if (d[7] && !fam)
                                dnad <= dnad + 32'(xfer_n(dnad[1:0], dbc));
                            if (d[6] && dbc != 24'd0)
                                dbc <= dbc - 24'(xfer_n(dnad[1:0], dbc));
                        end
                        6'h1A: if (lane_mode) begin
                            // one byte lane, its parity from CTEST7 DFP (p. 4-24)
                            if (lcnt[lane_sel] != 5'd16) begin
                                lanef[lane_sel][lcnt[lane_sel][3:0]] <= {ctest7[3], d};
                                lcnt[lane_sel] <= lcnt[lane_sel] + 5'd1;
                            end
                        end else if (fcnt + 7'(push_n) < 7'd64) begin
                            pb[push_n[1:0]] = d;
                            push_n = push_n + 3'd1;
                        end
                        6'h1B: ctest7 <= d;
                        6'h1C: temp[7:0] <= d;
                        6'h1D: temp[15:8] <= d;
                        6'h1E: temp[23:16] <= d;
                        6'h1F: temp[31:24] <= d;
                        6'h20: dfifo <= d[6:0];
                        6'h21: begin
                            i_abrt <= d[7];
                            i_rst <= d[6];
                            sigp <= d[5];
                        end
                        6'h22: begin
                            flf <= d[3];
                            fm <= d[1];
                            sm <= d[0];
                            if (d[2]) begin          // CLF
                                clf = 1'b1;
                                ilf <= 1'b0; olf <= 1'b0;
                            end
                        end
                        6'h23: lcrc <= 8'h00;        // any write clears it
                        6'h24: dbc[7:0] <= d;
                        6'h25: dbc[15:8] <= d;
                        6'h26: dbc[23:16] <= d;
                        6'h27: dcmd <= d;
                        6'h28: dnad[7:0] <= d;
                        6'h29: dnad[15:8] <= d;
                        6'h2A: dnad[23:16] <= d;
                        6'h2B: dnad[31:24] <= d;
                        6'h2C: dsp[7:0] <= d;
                        6'h2D: dsp[15:8] <= d;
                        6'h2E: dsp[23:16] <= d;
                        6'h2F: begin
                            dsp[31:24] <= d;
                            // the top byte starts SCRIPTS (p. 4-30)
                            if (!man) start = 1'b1;
                        end
                        6'h30: dsps[7:0] <= d;
                        6'h31: dsps[15:8] <= d;
                        6'h32: dsps[23:16] <= d;
                        6'h33: dsps[31:24] <= d;
                        6'h34: scratch[7:0] <= d;
                        6'h35: scratch[15:8] <= d;
                        6'h36: scratch[23:16] <= d;
                        6'h37: scratch[31:24] <= d;
                        6'h38: dmode <= d;
                        6'h39: dien <= d;
                        6'h3A: dwt <= d;
                        6'h3B: begin
                            dcntl <= {d[7:3], 1'b0, d[1:0]};
                            if (d[2]) start = 1'b1;  // STD
                        end
                        default: ;                   // read-only
                    endcase
                end
            end
        end

        // ---- read side effects ----
        if (r_en) begin
            for (int k = 0; k < 4; k++) begin
                if (w_be[k]) begin
                    ad = {w_a, 2'(k)};
                    unique case (ad)
                        6'h0C: rd_dstat = 1'b1;
                        6'h0D: rd_sstat0 = 1'b1;
                        6'h16: sigp <= 1'b0;
                        // the SCSI FIFO is empty: underflow (p. 4-20)
                        6'h17: if (sfcnt != 4'd0) begin
                            sfp_l <= sfifo[0][8];
                            for (int j = 0; j < 7; j++) sfifo[j] <= sfifo[j + 1];
                            sfcnt <= sfcnt - 4'd1;
                        end else ev_s = ev_s | S_SGE;
                        6'h1A: if (lane_mode) begin
                            if (lcnt[lane_sel] != 5'd0) begin
                                dfp_l <= lanef[lane_sel][0][8];
                                for (int j = 0; j < 15; j++) lanef[lane_sel][j] <= lanef[lane_sel][j + 1];
                                lcnt[lane_sel] <= lcnt[lane_sel] - 5'd1;
                            end
                        end else if (fcnt != 7'd0) begin
                            pop_n = 3'd1;
                            dfp_l <= ~^fifo[fhead];
                        end
                        default: ;
                    endcase
                end
            end
        end
        // A SCRIPTS read of CTEST2 (a move to SFBR, or a read-modify-
        // write) is a read of CTEST2 too, and clears ISTAT SIGP: p. 4-20,
        // "When this bit is read, the SIGP bit in the ISTAT register is
        // cleared", and p. 4-26, "the instructions at the alternate jump
        // address should check the status of SIGP" -- which a SCRIPT can
        // only do by reading CTEST2, as the A4000T Kickstart's SCRIPTS do
        // after WAIT RESELECT (MOVE CTEST2 & 0x40 TO SFBR). Without it SIGP
        // stays set and every later WAIT RESELECT jumps at once.
        if (ps == P_RW && !cs && dcmd[5:3] != 3'd5 && dbc[21:16] == 6'h16) begin
            sigp <= 1'b0;
        end

        // ---- SCSI sequencer ----

        req_q <= s_req;
        rst_q <= s_rst;
        // phase latched on the asserting edge of REQ (p. 4-17)
        if (s_req && !req_q) begin
            ph_l <= s_ph;
            if (con && !trg)
                req_unserv <= 1'b1;
        end
        if (!s_req)
            req_unserv <= 1'b0;

        // bus free seen while connected: the target has gone
        if (s_bsy || s_sel || o_bsy)
            free_cnt <= 4'd0;
        else if (cclk && free_cnt != 4'(T_SETTLE))
            free_cnt <= free_cnt + 4'd1;
        if (con && (qs == Q_CONN || qs == Q_IDLE) && !trg && free_cnt == 4'(T_SETTLE)) begin
            con <= 1'b0;
            qs <= Q_IDLE;
            x_ack <= 1'b0; x_den <= 1'b0; xs <= X_IDLE;
            socl[6] <= 1'b0; socl[3] <= 1'b0;
            req_unserv <= 1'b0;
            // unexpected unless after DISCONNECT or COMMAND COMPLETE;
            // in low-level mode every disconnect (p. 4-16)
            if (llm || !disc_ok)
                ev_s = ev_s | S_UDC;
        end

        // SCSI RST: edge sensitive (p. 4-16)
        if (s_rst && !rst_q) begin
            ev_s = ev_s | S_RST;
            con <= 1'b0;
            qs <= Q_IDLE;
            q_bsy <= 1'b0; q_sel <= 1'b0; q_den <= 1'b0;
            x_ack <= 1'b0; x_den <= 1'b0; xs <= X_IDLE;
            socl <= 8'h00;
            aip <= 1'b0;
            req_unserv <= 1'b0;
        end else begin
            // selection and reselection by another device
            unique case (qs)
            Q_IDLE, Q_FREE: begin
                if (qs == Q_FREE && (s_bsy || s_sel))
                    qdly <= 8'd0;
                else if (qs == Q_FREE && cclk) begin
                    if (qdly == 8'(T_BUSFREE)) begin
                        // bus free: arbitrate with BSY and our ID
                        q_bsy <= 1'b1;
                        q_db <= top_id(scid);
                        q_den <= 1'b1;
                        aip <= 1'b1;
                        qdly <= 8'd0;
                        qs <= Q_ARB;
                    end else
                        qdly <= qdly + 8'd1;
                end
                if (esr && !s_bsy && s_sel && (s_db & scid) != 8'h00 && !con) begin
                    q_sel_resel <= s_io;
                    lcrc <= s_db;
                    if (!com) sfbr <= s_db;
                    qdly <= 8'd0;
                    qs <= Q_RSP;
                end
            end
            Q_ARB: begin
                // SEL from another device: lost at once; a higher ID: lost
                // at the end of the arbitration delay (p. 4-5)
                if (s_sel) begin
                    q_bsy <= 1'b0; q_den <= 1'b0;
                    aip <= 1'b0;
                    qdly <= 8'd0;
                    if (!q_full) begin
                        loa <= 1'b1;
                        scntl0[5] <= 1'b0;
                        qs <= Q_IDLE;
                    end else
                        qs <= Q_FREE;
                end else if (cclk) begin
                    if (qdly == 8'(T_ARB)) begin
                        aip <= 1'b0;
                        if ((s_db & ~(top_id(scid) | (top_id(scid) - 8'd1))) != 8'h00) begin
                            q_bsy <= 1'b0; q_den <= 1'b0;
                            qdly <= 8'd0;
                            if (!q_full) begin
                                loa <= 1'b1;
                                scntl0[5] <= 1'b0;
                                qs <= Q_IDLE;
                            end else
                                qs <= Q_FREE;     // try again at the next bus free
                        end else if (!q_full) begin
                            // simple arbitration won: the CPU carries on
                            // through SOCL and SODL (p. 4-4)
                            con <= 1'b1;
                            socl[5] <= 1'b1;
                            sodl <= top_id(scid);
                            scntl1[6] <= 1'b1;
                            q_bsy <= 1'b0; q_den <= 1'b0;
                            scntl0[5] <= 1'b0;
                            ev_s = ev_s | S_FCMP;
                            qs <= Q_IDLE;
                        end else begin
                            woa <= 1'b1;
                            q_sel <= 1'b1;
                            qdly <= 8'd0;
                            qs <= Q_WON;
                        end
                    end else
                        qdly <= qdly + 8'd1;
                end
            end
            Q_WON: if (cclk) begin
                if (qdly == 8'(T_CLRSET)) begin
                    q_db <= top_id(scid) | sdid;
                    qdly <= 8'd0;
                    qs <= Q_SELID;
                end else
                    qdly <= qdly + 8'd1;
            end
            Q_SELID: if (cclk) begin
                if (qdly == 8'(T_DESKEW2)) begin
                    // release BSY; ATN with it (p. 4-5)
                    q_bsy <= 1'b0;
                    if (q_atn) socl[3] <= 1'b1;
                    sto_cnt <= 24'd0;
                    q_bsy_gone <= 1'b0;
                    qdly <= 8'd0;
                    qs <= Q_SELWAIT;
                end else
                    qdly <= qdly + 8'd1;
            end
            Q_SELWAIT: begin
                // our own BSY has to be seen gone before the target's counts
                if (!s_bsy)
                    q_bsy_gone <= 1'b1;
                if (s_bsy && q_bsy_gone) begin
                    qdly <= 8'd0;
                    qs <= Q_SELREL;
                end else if (cclk && !notime) begin
                    if (sto_cnt == 24'(STO_TICKS - 1)) begin
                        // selection time-out: SEL, ATN and the IDs go (p. 4-5)
                        q_sel <= 1'b0; q_den <= 1'b0;
                        socl[3] <= 1'b0;
                        scntl0[5] <= 1'b0;
                        sto_ev = 1'b1;
                        qs <= Q_IDLE;
                    end else
                        sto_cnt <= sto_cnt + 24'd1;
                end
            end
            Q_SELREL: if (cclk) begin
                if (qdly == 8'(T_DESKEW2)) begin
                    q_sel <= 1'b0; q_den <= 1'b0;
                    con <= 1'b1;
                    disc_ok <= 1'b0;
                    scntl0[5] <= 1'b0;
                    if (!q_scripts) ev_s = ev_s | S_FCMP;
                    qs <= Q_CONN;
                end else
                    qdly <= qdly + 8'd1;
            end
            Q_RSP: begin
                if (!s_sel) begin
                    qs <= Q_IDLE;                 // the other device gave up
                end else if (cclk) begin
                    if (qdly == 8'(T_DESKEW2)) begin
                        q_bsy <= 1'b1;
                        qs <= q_sel_resel ? Q_RESEL : Q_SELD;
                    end else
                        qdly <= qdly + 8'd1;
                end
            end
            Q_RESEL: if (!s_sel) begin
                // reselected: the target holds BSY now; release ours
                q_bsy <= 1'b0;
                con <= 1'b1;
                disc_ok <= 1'b0;
                aip <= 1'b0;
                if (!com) scntl0[0] <= 1'b0;   // auto-switch to initiator
                resel_ev = 1'b1;
                qs <= Q_CONN;
            end
            Q_SELD: if (!s_sel) begin
                // selected: we hold BSY as the target
                con <= 1'b1;
                aip <= 1'b0;
                if (!com) scntl0[0] <= 1'b1;   // auto-switch to target
                seld_ev = 1'b1;
                qs <= Q_CONN;
            end
            Q_CONN: if (!con) begin
                q_bsy <= 1'b0;
                qs <= Q_IDLE;
            end
            default: qs <= Q_IDLE;
            endcase
        end

        // ---- the byte handshake, initiator ----
        unique case (xs)
        X_IDLE: if (x_go && req_unserv && x_rem != 24'd0 && !x_halt && s_req) begin
            if (ph_l != x_ph) begin
                ;                           // phase mismatch: the processor sees it
            end else if (x_rx) begin
                if (!ilf) begin
                    sidl <= s_db;
                    sdp_l <= s_dbp;
                    ilf <= 1'b1;
                    if (x_first) sfbr <= s_db;
                    x_first <= 1'b0;
                    if (x_ph == PH_MIN) disc_ok <= (s_db == 8'h00) || (s_db == 8'h04);
                    // odd parity expected (p. 4-5)
                    if (epc && !(^{s_db, s_dbp})) begin
                        if (aap) socl[3] <= 1'b1;
                        if (dhp) x_par <= 1'b1;
                        else ev_s = ev_s | S_PAR;
                    end
                    x_ack <= 1'b1;
                    req_unserv <= 1'b0;
                    sto_cnt <= 24'd0;
                    xs <= X_RXW;
                end
            end else if (olf) begin
                x_den <= 1'b1;
                // ATN goes before the ACK of the last message out byte
                if (x_ph == PH_MOUT && x_rem == 24'd1)
                    socl[3] <= 1'b0;
                x_dly <= 8'(T_SETUP) + (scntl1[7] ? 8'd1 : 8'd0);
                xs <= X_TXD;
            end
        end
        X_TXD: if (cclk) begin
            if (x_dly == 8'd0) begin
                x_ack <= 1'b1;
                req_unserv <= 1'b0;
                sto_cnt <= 24'd0;
                xs <= X_TXW;
            end else
                x_dly <= x_dly - 8'd1;
        end
        X_TXW: if (!s_req) begin
            x_ack <= 1'b0;
            x_den <= 1'b0;
            olf <= 1'b0;
            x_rem <= x_rem - 24'd1;
            xs <= X_IDLE;
        end
        X_RXW: if (!s_req) begin
            // the last byte of a message in keeps ACK (p. 5-9)
            if (x_ph == PH_MIN && x_rem == 24'd1)
                socl[6] <= 1'b1;
            x_ack <= 1'b0;
            x_rem <= x_rem - 24'd1;
            xs <= X_IDLE;
        end
        default: xs <= X_IDLE;
        endcase

        // SODL from the FIFO (send), SIDL into the FIFO (receive)
        if (x_go && !x_rx && !olf && fcnt != 7'd0 && xs == X_IDLE && !x_halt) begin
            sodl <= fifo[fhead];
            olf <= 1'b1;
            pop_n = 3'd1;
            dfifo <= dfifo - 7'd1;
            lcrc <= lcrc ^ fifo[fhead];
        end
        if (x_go && x_rx && ilf && !x_halt) begin
            if (fcnt + 7'(push_n) < 7'd64) begin
                pb[push_n[1:0]] = sidl;
                push_n = push_n + 3'd1;
                ilf <= 1'b0;
                dfifo <= dfifo - 7'd1;
                lcrc <= lcrc ^ sidl;
            end
        end

        // ---- watchdog ----
        if (!m_req || mack) begin
            wd_cnt <= dwt;
            wd_sub <= 4'd0;
        end else if (bclk_en && dwt != 8'd0 && wd_cnt != 8'd0) begin
            wd_sub <= wd_sub + 4'd1;
            if (wd_sub == 4'd15)
                wd_cnt <= wd_cnt - 8'd1;
        end

        // ---- the SCRIPTS processor ----

        if (m_fault) begin
            m_req <= 1'b0;
            ev_d = ev_d | (merr ? D_BF : D_WTD);
            x_go <= 1'b0;
            ps <= P_IDLE;
        end else begin
        unique case (ps)
        P_IDLE: begin
            m_req <= 1'b0;
            x_go <= 1'b0;
            if (start && !llm) begin
                fidx <= 2'd0;
                ps <= P_FETCH;
            end
        end

        // fetch the two (memory move: three) words of an instruction
        P_FETCH: begin
            if (!m_req) begin
                if (fidx == 2'd0 && (sip || dip || abort_c))
                    ps <= P_IDLE;
                else begin
                    m_req <= 1'b1; m_wr <= 1'b0; m_fetch <= 1'b1;
                    m_addr <= dsp; m_siz <= 2'b00;
                end
            end else if (m_done) begin
                m_req <= 1'b0;
                dsp <= dsp + 32'd4;
                unique case (fidx)
                    2'd0: begin
                        dcmd <= m_rd[31:24];
                        dbc <= m_rd[23:0];
                        fidx <= 2'd1;
                    end
                    2'd1: begin
                        dsps <= m_rd;
                        if (dcmd[7:6] == 2'b11) fidx <= 2'd2;
                        else ps <= P_DECODE;
                    end
                    default: begin
                        temp <= m_rd;
                        ps <= P_DECODE;
                    end
                endcase
            end
        end

        P_DECODE: begin
            m_fetch <= 1'b0;
            // an interrupt during the fetch: the fetch completes, the
            // instruction does not start (p. 4-26)
            if (sip || dip || abort_c)
                ps <= P_IDLE;
            else
            unique case (itype)
            2'b00: begin                          // block move
                dnad <= dsps;
                if ((bm_ind && bm_ti) || (bm_op == trg)) begin
                    ev_d = ev_d | D_IID;           // reserved for this role
                    ps <= P_IDLE;
                end else if (trg) begin
                    // target role block moves are not modelled (doc: gaps)
                    ev_d = ev_d | D_IID;
                    ps <= P_IDLE;
                end else if (bm_ti) begin
                    adder <= dsa + sext24(dsps[23:0]);
                    m_req <= 1'b1; m_wr <= 1'b0; m_siz <= 2'b00;
                    m_fetch <= !fm;
                    m_addr <= dsa + sext24(dsps[23:0]);
                    bm_ti_second <= 1'b0;
                    ps <= P_TIF;
                end else if (bm_ind) begin
                    m_req <= 1'b1; m_wr <= 1'b0; m_siz <= 2'b00;
                    m_fetch <= !fm;
                    m_addr <= dsps;
                    ps <= P_INDF;
                end else if (dbc == 24'd0) begin
                    ev_d = ev_d | D_IID;
                    ps <= P_IDLE;
                end else
                    ps <= P_BM_PH;
            end
            2'b01: begin
                if (iopc >= 3'd5) begin
                    ps <= P_RW;
                end else if (iopc == 3'd4 || iopc == 3'd3) begin
                    // SET / CLEAR (p. 5-8)
                    if (io_atn) begin
                        ev_d = ev_d | D_IID;
                        ps <= P_IDLE;
                    end else begin
                        if (dbc[6]) socl[6] <= (iopc == 3'd3);
                        if (dbc[3]) socl[3] <= (iopc == 3'd3);
                        if (dbc[9]) scntl0[0] <= (iopc == 3'd3);
                        if (dbc[10]) carry <= (iopc == 3'd3);
                        ps <= P_END;
                    end
                end else if (io_atn && (iopc != 3'd0 || trg)) begin
                    ev_d = ev_d | D_IID;           // ATN only on SELECT
                    ps <= P_IDLE;
                end else begin
                    dnad <= dsps;
                    if (io_ti) begin
                        adder <= dsa + sext24(dbc);
                        m_req <= 1'b1; m_wr <= 1'b0; m_siz <= 2'b00;
                        m_fetch <= !fm;
                        m_addr <= dsa + sext24(dbc);
                        ps <= P_IO_TIF;
                    end else begin
                        if (iopc == 3'd0) sdid <= dbc[23:16];
                        ps <= P_IO_GO;
                    end
                end
            end
            2'b10: begin                          // transfer control
                if (iopc[2] || (tc_cy && (tc_cp || tc_cd))) begin
                    ev_d = ev_d | D_IID;
                    ps <= P_IDLE;
                end else if (tc_wait && !trg)
                    ps <= P_TC_WAIT;
                else
                    ps <= P_TC;
            end
            default: begin                        // memory move
                dnad <= dsps;
                if (dcmd[5:0] != 6'd0 || dsps[1:0] != temp[1:0] || dbc == 24'd0) begin
                    ev_d = ev_d | ((dcmd[5:0] != 6'd0 || dsps[1:0] != temp[1:0]) ? D_IID : 6'h00);
                    ps <= (dcmd[5:0] != 6'd0 || dsps[1:0] != temp[1:0]) ? P_IDLE : P_END;
                end else
                    ps <= P_MM_RD;
            end
            endcase
        end

        // table indirect block move: count, then address (p. 5-3)
        P_TIF: if (m_done) begin
            if (!bm_ti_second) begin
                dbc <= m_rd[23:0];
                m_addr <= m_addr + 32'd4;
                bm_ti_second <= 1'b1;
            end else begin
                dnad <= m_rd;
                m_req <= 1'b0;
                m_fetch <= 1'b0;
                if (dbc == 24'd0) begin
                    ev_d = ev_d | D_IID;
                    ps <= P_IDLE;
                end else
                    ps <= P_BM_PH;
            end
        end
        // indirect block move: the address of the address (p. 5-3)
        P_INDF: if (m_done) begin
            dnad <= m_rd;
            m_req <= 1'b0;
            m_fetch <= 1'b0;
            if (dbc == 24'd0) begin
                ev_d = ev_d | D_IID;
                ps <= P_IDLE;
            end else
                ps <= P_BM_PH;
        end

        // initiator block move: wait for an unserviced phase and compare
        P_BM_PH: begin
            if (sip || dip || abort_c)
                ps <= P_IDLE;
            else if (!con) begin
                ev_d = ev_d | D_IID;     // not connected (doc: unverified)
                ps <= P_IDLE;
            end else if (req_unserv && s_req) begin
                if (ph_l != iph) begin
                    ev_s = ev_s | S_MA;
                    ps <= P_IDLE;
                end else begin
                    x_go <= 1'b1;
                    x_rx <= iph[0];
                    x_ph <= iph;
                    x_rem <= dbc;
                    x_first <= 1'b1;
                    x_par <= 1'b0;
                    x_halt <= 1'b0;
                    x_mm <= 1'b0;
                    ddir <= iph[0];
                    dfifo <= dbc[6:0];
                    ps <= P_BM_RUN;
                end
            end
        end

        P_BM_RUN: begin
            // stop: an interrupt, an abort, or a phase mismatch
            if (!x_halt && xs == X_IDLE &&
                (sip || dip || abort_c || !con ||
                 (x_rem != 24'd0 && req_unserv && s_req && ph_l != x_ph))) begin
                x_halt <= 1'b1;
                // the mismatch is reported once the chip has stopped, the
                // FIFO written out (p. 4-26: it halts, then interrupts)
                x_mm <= con && x_rem != 24'd0 && req_unserv && s_req && ph_l != x_ph;
            end
            if (!m_req) begin
                if (!x_rx && !x_halt && dbc != 24'd0 && froom >= 7'(bm_n_rd)) begin
                    m_req <= 1'b1; m_wr <= 1'b0; m_fetch <= 1'b0;
                    m_addr <= dnad; m_siz <= siz_of(bm_n_rd);
                end else if (x_rx && dbc != 24'd0 && fcnt != 7'd0 &&
                             (x_halt ? 1'b1 : (fcnt >= 7'(xfer_n(dnad[1:0], dbc))))) begin
                    n = xfer_n(dnad[1:0], x_halt ? 24'(fcnt) : dbc);
                    m_req <= 1'b1; m_wr <= 1'b1; m_fetch <= 1'b0;
                    m_addr <= dnad; m_siz <= siz_of(n);
                    tgt = 32'h0;
                    for (int k = 0; k < 4; k++)
                        if (k < int'(n))
                            tgt[8 * lane_of(dnad[1:0] + 2'(k), big_lit) +: 8] = fifo[6'(fhead + 6'(k))];
                    m_wdata <= tgt;
                end else if (x_halt && (x_rx ? (fcnt == 7'd0 || dbc == 24'd0) : 1'b1)) begin
                    x_go <= 1'b0;
                    if (x_mm) ev_s = ev_s | S_MA;
                    if (x_par) ev_s = ev_s | S_PAR;
                    ps <= P_IDLE;
                end else if (!x_halt && xs == X_IDLE && dbc == 24'd0 &&
                             (x_rx || (fcnt == 7'd0 && !olf))) begin
                    x_go <= 1'b0;
                    if (x_par) begin
                        ev_s = ev_s | S_PAR;
                        ps <= P_IDLE;
                    end else
                        ps <= P_END;
                end
            end else if (m_done) begin
                m_req <= 1'b0;
                n = (m_siz == 2'b01) ? 3'd1 : (m_siz == 2'b10) ? 3'd2 : 3'd4;
                if (!fam) dnad <= dnad + 32'(n);
                dbc <= dbc - 24'(n);
                if (!m_wr) begin
                    for (int k = 0; k < 4; k++)
                        if (k < int'(n)) pb[k] = rbyte(m_rd, m_addr[1:0], 2'(k), big_lit);
                    push_n = n;
                end else
                    pop_n = n;
            end
        end

        // I/O: table indirect fetch of ID and SXFER (p. 5-8)
        P_IO_TIF: if (m_done) begin
            m_req <= 1'b0;
            m_fetch <= 1'b0;
            sdid <= m_rd[23:16];
            sxfer[6:0] <= m_rd[14:8];
            ps <= P_IO_GO;
        end

        P_IO_GO: begin
            unique case ({trg, iopc})
            4'b0_000: begin                       // SELECT
                if (con) begin
                    ev_d = ev_d | D_IID;     // already connected (doc: unverified)
                    ps <= P_IDLE;
                end else begin
                    q_full <= 1'b1;
                    q_atn <= io_atn;
                    q_scripts <= 1'b1;
                    if (qs == Q_IDLE) begin
                        qdly <= 8'd0;
                        qs <= Q_FREE;
                    end
                    ps <= P_IO_SEL;
                end
            end
            4'b0_001: ps <= P_IO_WDISC;           // WAIT DISCONNECT
            4'b0_010, 4'b1_010: ps <= P_IO_WAIT;  // WAIT RESELECT / SELECT
            4'b1_001: begin                       // DISCONNECT
                con <= 1'b0;
                socl <= 8'h00;
                q_bsy <= 1'b0;
                qs <= Q_IDLE;
                ps <= P_END;
            end
            default: begin                        // RESELECT: target role
                ev_d = ev_d | D_IID;              // not modelled (doc: gaps)
                ps <= P_IDLE;
            end
            endcase
        end

        P_IO_SEL: begin
            if (resel_ev || seld_ev) begin
                // (re)selected before winning: the alternate address
                dsp <= io_rel ? dsp + sext24(dnad[23:0]) : dnad;
                if (io_rel) adder <= dsp + sext24(dnad[23:0]);
                ps <= P_END;
            end else if (qs == Q_CONN && con) begin
                ps <= P_END;
            end else if (sto_ev) begin
                ps <= P_IDLE;
            end else if ((sip || dip || abort_c) &&
                         (qs == Q_FREE || qs == Q_ARB || qs == Q_IDLE)) begin
                q_bsy <= 1'b0; q_den <= 1'b0; aip <= 1'b0;
                qs <= Q_IDLE;
                ps <= P_IDLE;
            end
        end

        // WAIT RESELECT (initiator) / WAIT SELECT (target)
        P_IO_WAIT: begin
            if ((con && qs == Q_CONN && (trg == iopc[0] ? 1'b0 : 1'b1)) ||
                (trg ? seld_ev : resel_ev)) begin
                ps <= P_END;
            end else if ((con && qs == Q_CONN) || (trg ? resel_ev : seld_ev) || sigp) begin
                dsp <= io_rel ? dsp + sext24(dnad[23:0]) : dnad;
                if (io_rel) adder <= dsp + sext24(dnad[23:0]);
                ps <= P_END;
            end else if (sip || dip || abort_c)
                ps <= P_IDLE;
        end

        // WAIT DISCONNECT (p. 5-7)
        P_IO_WDISC: begin
            if (!con)
                ps <= P_END;
            else if (req_unserv && s_req) begin
                ev_d = ev_d | D_IID;              // REQ without a disconnect
                ps <= P_IDLE;
            end else if (sip || dip || abort_c)
                ps <= P_IDLE;
        end

        P_TC_WAIT: begin
            if (sip || dip || abort_c)
                ps <= P_IDLE;
            else if (!con) begin
                ;                                 // UDC will follow
            end else if (req_unserv && s_req)
                ps <= P_TC;
        end

        P_TC: begin
            tgt = tc_rel ? dsp + sext24(dsps[23:0]) : dsps;
            if (tc_rel) adder <= tgt;
            if (tc_take) begin
                unique case (iopc[1:0])
                    2'd0: dsp <= tgt;                  // JUMP
                    2'd1: begin                        // CALL
                        temp <= dsp;
                        dsp <= tgt;
                    end
                    2'd2: dsp <= temp;                 // RETURN
                    default: ;                         // INT
                endcase
            end
            if (tc_take && iopc[1:0] == 2'd3) begin
                ev_d = ev_d | D_SIR;
                ps <= P_IDLE;
            end else
                ps <= P_END;
        end

        // read/write a register (p. 5-11)
        // (the write itself goes through the register write above, which
        // gives the CPU's slave access priority: the instruction waits)
        P_RW: if (!cs) begin
            if (dcmd[2:1] == 2'd3)
                carry <= rw_sum[8];
            ps <= P_END;
        end

        // memory move: through the FIFO, a transfer at a time (p. 5-16)
        P_MM_RD: begin
            if (!m_req) begin
                if (sip || dip || abort_c)
                    ps <= P_IDLE;
                else begin
                    m_req <= 1'b1; m_wr <= 1'b0; m_fetch <= 1'b0;
                    m_addr <= dnad; m_siz <= siz_of(bm_n_rd);
                end
            end else if (m_done) begin
                m_req <= 1'b0;
                n = (m_siz == 2'b01) ? 3'd1 : (m_siz == 2'b10) ? 3'd2 : 3'd4;
                // the data goes back out on the lanes it came in on
                m_wdata <= m_rd;
                dnad <= dnad + 32'(n);
                ps <= P_MM_WR;
            end
        end
        P_MM_WR: begin
            if (!m_req) begin
                m_req <= 1'b1; m_wr <= 1'b1;
                m_addr <= temp;
            end else if (m_done) begin
                m_req <= 1'b0;
                n = (m_siz == 2'b01) ? 3'd1 : (m_siz == 2'b10) ? 3'd2 : 3'd4;
                temp <= temp + 32'(n);
                dbc <= dbc - 24'(n);
                ps <= (dbc == 24'(n)) ? P_END : P_MM_RD;
            end
        end

        // an instruction is done
        P_END: begin
            if (ssm) begin
                ev_d = ev_d | D_SSI;
                ps <= P_IDLE;
            end else begin
                fidx <= 2'd0;
                ps <= P_FETCH;
            end
        end

        default: ps <= P_IDLE;
        endcase
        end

        // the low-level start sequence (SCNTL0 START, p. 4-5)
        if (ll_start && qs == Q_IDLE && !con) begin
            q_full <= (ll_mode == 2'b11);
            q_atn <= ll_atn;
            q_scripts <= 1'b0;
            loa <= 1'b0; woa <= 1'b0;
            qdly <= 8'd0;
            qs <= Q_FREE;
        end
        if (ps == P_IO_GO && !trg && iopc == 3'd0 && !con)
            woa <= 1'b0;

        // the 250 ms bus activity timer: byte to byte and wait disconnect
        // (the selection timer is the sequencer's, in Q_SELWAIT)
        if (qs != Q_SELWAIT) begin
            if ((ps == P_BM_PH || ps == P_TC_WAIT || ps == P_IO_WDISC ||
                 (ps == P_BM_RUN && xs == X_IDLE)) && con && !btd && !notime &&
                !(s_req && !req_q)) begin
                if (cclk) begin
                    if (sto_cnt == 24'(STO_TICKS - 1)) begin
                        sto_ev = 1'b1;
                        sto_cnt <= 24'd0;
                    end else
                        sto_cnt <= sto_cnt + 24'd1;
                end
            end else
                sto_cnt <= 24'd0;
        end
        if (sto_ev)
            ev_s = ev_s | S_STO;

        // (re)selection that no instruction is waiting for
        if ((seld_ev || resel_ev) && ps != P_IO_SEL && ps != P_IO_WAIT)
            ev_s = ev_s | S_SEL;

        // abort: level sensitive, re-raised until ISTAT ABRT is cleared
        if (abort_c && !dstat_v[4] && !dstat_p[4])
            ev_d = ev_d | D_ABRT;

        // ---- interrupt status, stacking (p. 4-26) ----
        sv = sstat0_v; dv = dstat_v; sp = sstat0_p; dp = dstat_p;
        if (rd_sstat0) sv = 8'h00;
        if (rd_dstat) dv = 6'h00;
        if (sip || dip) begin
            // a bit the visible register already holds is not stacked again
            // (UNVERIFIED: 167Bug's NCR IRQ reads CTEST3 twice on an empty
            // SCSI FIFO and wants one SGE, gone after one read of SSTAT0)
            sp = sp | (ev_s & ~sv);
            dp = dp | ev_d;
        end else begin
            sv = sv | ev_s;
            dv = dv | ev_d;
        end
        sip_n = |(sv & sip_mask);
        dip_n = |dv;
        if (!sip_n && !dip_n && (sp != 8'h00 || dp != 6'h00)) begin
            sv = sv | sp;
            dv = dv | dp;
            sp = 8'h00;
            dp = 6'h00;
        end
        sstat0_v <= sv; dstat_v <= dv; sstat0_p <= sp; dstat_p <= dp;
        // IRQ/ is latched until a status register is read (p. 4-8)
        irq_l <= (|(sv & sien)) || (|(dv & dien[5:0])) ||
                 (irq_l && !(rd_sstat0 || rd_dstat));

        // ---- the FIFO ----
        fcnt_n = fcnt + 7'(push_n) - 7'(pop_n);
        for (int k = 0; k < 4; k++)
            if (k < int'(push_n))
                fifo[6'(ftail + 6'(k))] <= pb[k];
        ftail <= ftail + 6'(push_n);
        fhead <= fhead + 6'(pop_n);
        fcnt <= fcnt_n;
        if (clf) begin
            fhead <= 6'd0; ftail <= 6'd0; fcnt <= 7'd0;
            sfcnt <= 4'd0;
            for (int j = 0; j < 4; j++) lcnt[j] <= 5'd0;
        end

        // ---- reset ----
        if (rst_any) begin
            // ISTAT RST keeps DCNTL EA and DMODE FC1 (p. 4-26)
            if (rst) begin
                dcntl <= 8'h00;
                dmode <= 8'h00;
                i_rst <= 1'b0;
            end else begin
                dcntl <= {2'b00, dcntl[5], 5'b00000};
                dmode <= {3'b000, dmode[4], 4'b0000};
            end
            scntl0 <= 8'hC0; scntl1 <= 8'h00; sdid <= 8'h00; sien <= 8'h00;
            scid <= 8'h00; sxfer <= 8'h00; sodl <= 8'h00; socl <= 8'h00;
            sfbr <= 8'h00; sidl <= 8'h00; sscf <= 2'b00; con <= 1'b0;
            dstat_v <= 6'h00; dstat_p <= 6'h00; sstat0_v <= 8'h00; sstat0_p <= 8'h00;
            ilf <= 1'b0; olf <= 1'b0; aip <= 1'b0; loa <= 1'b0; woa <= 1'b0;
            sdp_l <= 1'b0; ph_l <= 3'd0;
            dsa <= 32'd0; temp <= 32'd0; dnad <= 32'd0; dsp <= 32'd0;
            dsps <= 32'd0; scratch <= 32'd0; adder <= 32'd0; dbc <= 24'd0;
            dcmd <= 8'h00; ctest0_rw <= 5'd0; ddir <= 1'b0; masr <= 1'b0;
            eop_i <= 1'b0; dreq_i <= 1'b0; dack_i <= 1'b0; dfp_l <= 1'b0;
            dfifo <= 7'd0; i_abrt <= 1'b0; sigp <= 1'b0;
            flf <= 1'b0; fm <= 1'b0; sm <= 1'b0; carry <= 1'b0; irq_l <= 1'b0;
            ctest4 <= 8'h00; ctest7 <= 8'h00; lcrc <= 8'h00; dien <= 8'h00;
            dwt <= 8'h00;
            fhead <= 6'd0; ftail <= 6'd0; fcnt <= 7'd0;
            sfcnt <= 4'd0; sfp_l <= 1'b0;
            for (int j = 0; j < 4; j++) lcnt[j] <= 5'd0;
            cdiv <= 2'd0;
            qs <= Q_IDLE; xs <= X_IDLE; qdly <= 8'd0;
            q_bsy <= 1'b0; q_sel <= 1'b0; q_den <= 1'b0; q_db <= 8'h00;
            q_full <= 1'b0; q_atn <= 1'b0; q_scripts <= 1'b0;
            q_sel_resel <= 1'b0; q_bsy_gone <= 1'b0;
            x_ack <= 1'b0; x_den <= 1'b0; x_dly <= 8'd0;
            req_unserv <= 1'b0; disc_ok <= 1'b0; free_cnt <= 4'd0;
            sto_cnt <= 24'd0;
            x_go <= 1'b0; x_rx <= 1'b0; x_halt <= 1'b0; x_ph <= 3'd0;
            x_rem <= 24'd0; x_first <= 1'b0; x_par <= 1'b0; x_mm <= 1'b0;
            ps <= P_IDLE; fidx <= 2'd0; bm_ti_second <= 1'b0;
            m_req <= 1'b0; m_wr <= 1'b0; m_fetch <= 1'b0;
            m_addr <= 32'd0; m_wdata <= 32'd0; m_siz <= 2'b00;
            wd_cnt <= 8'd0; wd_sub <= 4'd0;
        end
    end

`ifdef NCR710_DEBUG
    qst_t qs_d; pst_t ps_d; xst_t xs_d;
    always_ff @(posedge clk) begin
        qs_d <= qs; ps_d <= ps; xs_d <= xs;
        if (qs != qs_d || ps != ps_d || xs != xs_d)
            $display("%0t qs=%s ps=%s xs=%s con=%b sbcl=%02x db=%02x x_rem=%0d dbc=%0d fcnt=%0d olf=%b ilf=%b runs=%b", $time,
                     qs.name(), ps.name(), xs.name(), con, sbcl_live, s_db, x_rem, dbc, fcnt, olf, ilf, req_unserv);
    end
`endif
    wire unused = ^{sscf, s_ack, flf, scntl1[4], scntl1[1:0], dcntl[2], dien[7:6]};

endmodule

`default_nettype wire
