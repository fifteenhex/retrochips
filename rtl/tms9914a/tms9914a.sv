// tms9914a.sv - Texas Instruments TMS9914A GPIB (IEEE-488) controller,
// functional core.
//
// Source: "TMS9914A General Purpose Interface Bus (GPIB) Controller Data
// Manual" (TI, Dec 1982); "p." below is its page, chapter-page.
// doc/tms9914a.md has every fact with its page and what the manual does
// not settle.
//
// ONE CLOCK, ONE ENABLE. `tick` is one `clk` per cycle of the part's own
// clock (5 MHz on most boards): the source handshake's T1 settling delay
// (11 ticks, 6 with stdl, 3 with vstdl, p.2-9) and the fget pulse are
// counted in it; every other state change happens on the clock.
//
// THE HOST BUS is the part's register interface with the strobes decoded:
// `cs` with `rd` or `wr` for one clock is one access; `dout` is
// combinational from the current state, and a read's side effects (an
// interrupt status register cleared, the Data In register taken) land on
// that clock's edge. RS2..0 select (Tables 2-1, 2-2, p.2-2):
//
//   read:  0 Int Status 0   1 Int Status 1   2 Address Status
//          3 Bus Status     4, 5 nothing (the data lines float)
//          6 Command Pass Through   7 Data In
//   write: 0 Int Mask 0     1 Int Mask 1     2 nothing
//          3 Auxiliary Command     4 Address     5 Serial Poll
//          6 Parallel Poll  7 Data Out
//
// Bits are numbered as on this side of the bus: the manual's D0 is the
// most significant (bit 7 here), D7 the least.
//
// THE GPIB is eight open-collector management lines and eight data lines.
// `*_out` are what this part asserts (1 = pulls the line true, low on the
// cable); `ext_*` what every other device asserts. The line is the OR of
// the two, computed here, so a host with nothing else on the cable ties
// `ext_*` to 0. The transceivers' direction (TE, CONT) is not modelled.
//
// What is modelled (p. 2-2 to 2-10, ch.3): the interrupt registers, the
// auxiliary commands, addressing by MLA/MTA/OTA/UNL/UNT and by lon/ton,
// the source and acceptor handshakes (T1, RFD holdoff on every byte until
// the Data In register is read, on all data with hdfa, on END with hdfe,
// DAC holdoff on the unmasked command interrupts until dacr), the
// controller (sic, sre, tca, tcs, gts, rqc, rlc), remote/local with
// local lockout, serial poll (as a device), parallel poll (rpp as a
// controller, the PPR as a device), EOI with feoi, the ERR interrupt when
// a byte finds no acceptor. What is not: secondary addressing (APT, pts:
// stored, not acted on), the shadow handshake, dual primary addressing
// (edpa is stored), TR beyond its level, the exact timing of the
// handshake beyond T1.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module tms9914a (
    input  var logic       clk,
    input  var logic       rst,        // the RESET pin, synchronous, active high
    input  var logic       tick,       // one clk per cycle of the part's clock

    // host bus, strobes decoded
    input  var logic       cs,
    input  var logic       rd,         // one clock: a read access
    input  var logic       wr,         // one clock: a write access
    input  var logic [2:0] rs,         // RS2..RS0
    input  var logic [7:0] din,
    output var logic [7:0] dout,
    output var logic       dout_oe,    // this chip is driving the host's data lines
    output var logic       int_pull,   // INT, open drain: 1 = pulling low
    output var logic       tr,         // TR (trigger), active high
    input  var logic       dma_gr,     // ACCGR asserted (level, 1 = granted)
    output var logic       accrq,      // ACCRQ asserted (1 = requesting a DMA cycle)

    // the GPIB: what this part asserts, and what the others do (1 = true)
    output var logic       atn_out, dav_out, ndac_out, nrfd_out, eoi_out,
                           srq_out, ifc_out, ren_out,
    output var logic [7:0] dio_out,    // DIO8..1, 1 = true (low on the cable)
    input  var logic       ext_atn, ext_dav, ext_ndac, ext_nrfd, ext_eoi,
                           ext_srq, ext_ifc, ext_ren,
    input  var logic [7:0] ext_dio,
    output var logic       cic,        // in charge: the CONT pin's sense (CONT low)
    output var logic       te          // the TE pin (talk enable, active high)
);
    // ---- the lines ---------------------------------------------------------
    wire atn  = atn_out  || ext_atn;
    wire dav  = dav_out  || ext_dav;
    wire ndac = ndac_out || ext_ndac;
    wire nrfd = nrfd_out || ext_nrfd;
    wire eoi  = eoi_out  || ext_eoi;
    wire srq  = srq_out  || ext_srq;
    wire ifc  = ifc_out  || ext_ifc;
    wire ren  = ren_out  || ext_ren;
    wire [7:0] dio = dio_out | ext_dio;

    // ---- host accesses ---------------------------------------------------
    wire w_imr0 = cs && wr && rs == 3'd0;
    wire w_imr1 = cs && wr && rs == 3'd1;
    wire w_aux  = cs && wr && rs == 3'd3;
    wire w_adr  = cs && wr && rs == 3'd4;
    wire w_spr  = cs && wr && rs == 3'd5;
    wire w_ppr  = cs && wr && rs == 3'd6;
    wire w_dor  = cs && wr && rs == 3'd7;
    wire r_isr0 = cs && rd && rs == 3'd0;
    wire r_isr1 = cs && rd && rs == 3'd1;
    wire r_dir  = cs && rd && rs == 3'd7;

    // ---- auxiliary commands (Table 2-3, p.2-5; descriptions p.2-6..2-9) ----
    localparam logic [4:0] A_SWRST = 5'h00, A_DACR = 5'h01, A_RHDF = 5'h02, A_HDFA = 5'h03,
                           A_HDFE = 5'h04, A_NBAF = 5'h05, A_FGET = 5'h06, A_RTL = 5'h07,
                           A_FEOI = 5'h08, A_LON = 5'h09, A_TON = 5'h0A, A_GTS = 5'h0B,
                           A_TCA = 5'h0C, A_TCS = 5'h0D, A_RPP = 5'h0E, A_SIC = 5'h0F,
                           A_SRE = 5'h10, A_RQC = 5'h11, A_RLC = 5'h12, A_DAI = 5'h13,
                           A_PTS = 5'h14, A_STDL = 5'h15, A_SHDW = 5'h16, A_VSTDL = 5'h17,
                           A_RSV2 = 5'h18;
    wire       a_cs = din[7];
    wire [4:0] a_f  = din[4:0];
    function automatic logic aux(input logic [4:0] f);
        return w_aux && a_f == f;
    endfunction

    logic swrst, hdfa, hdfe, rtl_f, sic_f, sre_f, rpp_f, dai_f, pts_f, stdl_f, shdw_f,
          vstdl_f, rsv2_f, fget_f, feoi_f;
    logic [7:0] imr0, imr1, adr, spr, ppr, dor, dir, cpt;
    logic       nba;                        // a byte waits in the Data Out register

    always_ff @(posedge clk) begin
        if (rst) begin
            // the RESET pin clears every clear/set feature and sets swrst
            // (p.2-6); the masks power on random (p.2-2), zero here
            swrst <= 1'b1; hdfa <= 1'b0; hdfe <= 1'b0; rtl_f <= 1'b0; sic_f <= 1'b0;
            sre_f <= 1'b0; rpp_f <= 1'b0; dai_f <= 1'b0; pts_f <= 1'b0; stdl_f <= 1'b0;
            shdw_f <= 1'b0; vstdl_f <= 1'b0; rsv2_f <= 1'b0; fget_f <= 1'b0;
            imr0 <= 8'h00; imr1 <= 8'h00; spr <= 8'h00; ppr <= 8'h00;
        end else begin
            if (aux(A_SWRST)) swrst   <= a_cs;
            if (aux(A_HDFA))  hdfa    <= a_cs;
            if (aux(A_HDFE))  hdfe    <= a_cs;
            if (aux(A_RTL))   rtl_f   <= a_cs;
            if (aux(A_SIC))   sic_f   <= a_cs;
            if (aux(A_SRE))   sre_f   <= a_cs;
            if (aux(A_RPP))   rpp_f   <= a_cs;
            if (aux(A_DAI))   dai_f   <= a_cs;
            if (aux(A_PTS))   pts_f   <= a_cs;
            if (aux(A_STDL))  stdl_f  <= a_cs;
            if (aux(A_SHDW))  shdw_f  <= a_cs;
            if (aux(A_VSTDL)) vstdl_f <= a_cs;
            if (aux(A_RSV2))  rsv2_f  <= a_cs;
            if (aux(A_FGET))  fget_f  <= a_cs;
            if (w_imr0) imr0 <= din;
            if (w_imr1) imr1 <= din;
            if (w_spr)  spr  <= din;
            if (w_ppr)  ppr  <= din;
        end
    end
    // the Address Register is not cleared by swrst or the RESET pin (p.2-5)
    always_ff @(posedge clk) if (w_adr) adr <= din;
    wire dal  = adr[6];
    wire dat  = adr[5];
    wire [4:0] myaddr = adr[4:0];

    // ---- the controller (C function, p.2-8, 3-12) --------------------------
    // CIDS idle, CSBS standby (in charge, ATN false), CACS active (ATN true)
    typedef enum logic [1:0] { C_IDS, C_SBS, C_ACS } cst_e;
    cst_e cst;
    logic rqc_pend;
    wire ifcin = ext_ifc;           // IFC from someone else (p.3-6: IFCIN excludes its own)
    always_ff @(posedge clk) begin
        if (rst || swrst) cst <= C_IDS;
        else if (ifcin && !sic_f) cst <= C_IDS;
        else if (sic_f) cst <= C_ACS;                  // "put into the controller active state"
        else if (cst != C_IDS && aux(A_RLC)) cst <= C_IDS;
        else if (cst == C_ACS && aux(A_GTS)) cst <= C_SBS;
        else if (cst == C_SBS && (aux(A_TCA) || aux(A_TCS))) cst <= C_ACS;
        else if (cst == C_IDS && rqc_pend && !ext_atn) cst <= C_ACS;
    end
    always_ff @(posedge clk)
        if (rst || swrst || cst != C_IDS) rqc_pend <= 1'b0;
        else if (aux(A_RQC)) rqc_pend <= 1'b1;
    assign cic = cst != C_IDS;

    // ---- remote/local (p.2-7, 3-5) ------------------------------------------
    logic rem, llo;

    // ---- the acceptor handshake and the commands it takes -------------------
    // The AH function is active while ATN is true (every command is taken,
    // the controller's own included) or the part is an active listener.
    typedef enum logic [2:0] { AH_IDS, AH_NRS, AH_CRS, AH_CDS, AH_WNS } ahst_e;
    ahst_e ah;
    logic lads, tads, lpas, tpas, ulpa, spms, spas_st;
    logic rfd_hold, dac_hold, end_hold;
    wire  lacs = lads && !atn;
    wire  tacs = tads && !atn;
    wire  ah_on = !swrst && (atn || lacs);

    // the command in hand (ACDS with ATN true)
    wire [6:0] cmd   = dio[6:0];
    wire is_ucg = cmd[6:4] == 3'b001;                  // 0x10-0x1F
    wire is_acg = cmd[6:4] == 3'b000;                  // 0x00-0x0F
    wire is_lag = cmd[6:5] == 2'b01;                   // 0x20-0x3F
    wire is_tag = cmd[6:5] == 2'b10;                   // 0x40-0x5F
    wire is_scg = cmd[6:5] == 2'b11;                   // secondary
    wire unl    = cmd == 7'h3F;
    wire unt    = cmd == 7'h5F;
    wire mla    = is_lag && !unl && cmd[4:0] == myaddr && !dal;
    wire mta    = is_tag && !unt && cmd[4:0] == myaddr && !dat;
    wire ota    = is_tag && !unt && !mta;
    wire c_llo  = cmd == 7'h11, c_dcl = cmd == 7'h14, c_spe = cmd == 7'h18, c_spd = cmd == 7'h19;
    wire c_gtl  = cmd == 7'h01, c_sdc = cmd == 7'h04, c_get = cmd == 7'h08;
    wire c_ppu  = cmd == 7'h15, c_ppc = cmd == 7'h05, c_tct = cmd == 7'h09;
    wire recog_u = c_llo || c_dcl || c_spe || c_spd || c_ppu;
    wire recog_a = c_gtl || c_sdc || c_get;
    // UNC (p.2-4): an unrecognised universal command, an unrecognised
    // addressed one in LADS (TCT only in TADS), a secondary with pts
    wire unc_cmd = (is_ucg && !recog_u) ||
                   (is_acg && !recog_a && !c_tct && lads) || (is_acg && c_ppc && lads) ||
                   (c_tct && tads) || (is_scg && pts_f);
    // DAC holdoff when the interrupt it sets is unmasked (p.2-3)
    wire get_ev  = c_get && lads;
    wire dcas_ev = c_dcl || (c_sdc && lads);
    wire ma_ev   = mla || mta;

    // the ISR events of this edge, gathered below
    logic ev_bi, ev_end, ev_mac, ev_get, ev_unc, ev_dcas, ev_ma;

    // the acceptor
    always_ff @(posedge clk) begin
        ev_bi <= 1'b0; ev_end <= 1'b0; ev_mac <= 1'b0; ev_get <= 1'b0; ev_unc <= 1'b0;
        ev_dcas <= 1'b0; ev_ma <= 1'b0;
        if (rst || swrst) begin
            ah <= AH_IDS; rfd_hold <= 1'b0; dac_hold <= 1'b0; end_hold <= 1'b0;
            lads <= 1'b0; tads <= 1'b0; lpas <= 1'b0; tpas <= 1'b0; ulpa <= 1'b0;
            spms <= 1'b0; cpt <= 8'h00;
            if (rst) dir <= 8'h00;
        end else begin
            if (aux(A_RHDF)) begin rfd_hold <= 1'b0; end_hold <= 1'b0; end
            if (aux(A_DACR)) dac_hold <= 1'b0;
            if (r_dir && !hdfa && !end_hold) rfd_hold <= 1'b0;
            // lon/ton (p.2-8, Figures 3-4, 3-5): immediate; the listener
            // and talker address functions unaddress each other
            if (aux(A_LON)) begin
                lads <= a_cs && !dal;
                if (a_cs && !dal) tads <= 1'b0;
            end
            if (aux(A_TON)) begin
                tads <= a_cs && !dat;
                if (a_cs && !dat) lads <= 1'b0;
            end
            // IFC (another's, or the part's own sic) returns both to idle
            if (ifcin || sic_f) begin lads <= 1'b0; tads <= 1'b0; spms <= 1'b0; end
            unique case (ah)
                AH_IDS: if (ah_on) ah <= AH_NRS;
                AH_NRS: if (!ah_on) ah <= AH_IDS;
                        else if (!dav && !(atn ? dac_hold : rfd_hold)) ah <= AH_CRS;
                AH_CRS: if (!ah_on) ah <= AH_IDS;
                        else if (dav) ah <= AH_CDS;
                AH_CDS: begin
                    if (!ah_on) ah <= AH_IDS;
                    else if (atn) begin
                        // a command (ACDS1)
                        if (is_lag || is_tag) begin
                            if (unl) lads <= 1'b0;
                            else if (mla) begin
                                if (!lads) ev_mac <= 1'b1;
                                lads <= 1'b1; tads <= 1'b0; ulpa <= cmd[0];
                            end
                            if (unt || ota) begin
                                if (tads) ev_mac <= 1'b1;
                                tads <= 1'b0;
                            end
                            if (mta) begin
                                if (!tads) ev_mac <= 1'b1;
                                tads <= 1'b1; lads <= 1'b0; ulpa <= cmd[0];
                            end
                            lpas <= mla;
                            tpas <= mta;
                        end
                        if (c_spe) spms <= 1'b1;
                        if (c_spd) spms <= 1'b0;
                        if (unc_cmd) cpt <= dio;
                        ev_get  <= get_ev;
                        ev_unc  <= unc_cmd;
                        ev_dcas <= dcas_ev;
                        ev_ma   <= ma_ev;
                        if ((get_ev && imr1[7]) || (unc_cmd && imr1[5]) ||
                            (dcas_ev && imr1[3]) || (ma_ev && imr1[2]))
                            dac_hold <= 1'b1;
                        ah <= AH_WNS;
                    end else begin
                        // a data byte for this listener
                        dir <= dio;
                        ev_bi <= 1'b1;
                        ev_end <= eoi;
                        // RFD holdoff on every byte until Data In is read
                        // (p.2-3), on all data with hdfa, on END with hdfe
                        rfd_hold <= 1'b1;
                        end_hold <= hdfe && eoi;
                        ah <= AH_WNS;
                    end
                end
                AH_WNS: if (!ah_on) ah <= AH_IDS;
                        else if (!dav) ah <= AH_NRS;
                default: ah <= AH_IDS;
            endcase
        end
    end
    // NRFD while not ready; NDAC until a byte is accepted (and through a
    // DAC holdoff)
    assign nrfd_out = (ah == AH_NRS) || (ah == AH_CDS);
    assign ndac_out = (ah == AH_NRS) || (ah == AH_CRS) || (ah == AH_CDS) ||
                      (ah == AH_WNS && atn && dac_hold);

    // ---- remote/local, local lockout (p.2-7, IEEE-488 RL) -------------------
    logic rem_q, lads_q;
    always_ff @(posedge clk) lads_q <= (rst || swrst) ? 1'b0 : lads;
    always_ff @(posedge clk) begin
        if (rst || swrst) begin rem <= 1'b0; llo <= 1'b0; end
        else begin
            if (!ren) begin rem <= 1'b0; llo <= 1'b0; end
            else begin
                // REMS on being addressed to listen with REN true (MLA,
                // or lon: the boot ROM of an HP 340 expects REM after lon)
                if (lads && !lads_q && !(rtl_f && !llo)) rem <= 1'b1;
                if (ah == AH_CDS && atn && c_gtl && lads) rem <= 1'b0;
                if (aux(A_RTL) && !llo) rem <= 1'b0;
                if (ah == AH_CDS && atn && c_llo) llo <= 1'b1;
            end
        end
    end
    always_ff @(posedge clk) rem_q <= (rst || swrst) ? 1'b0 : rem;
    wire ev_rlc = rem != rem_q;

    // ---- the source handshake (p.2-3, ch.3 SH) ------------------------------
    typedef enum logic [2:0] { SH_IDS, SH_GNS, SH_DYS, SH_TRS, SH_WNS, SH_ERS } shst_e;
    shst_e sh;
    wire sh_on = !swrst && ((cst == C_ACS) || tacs);
    logic [3:0] t1;
    logic       first_byte, eoi_send;
    wire  [3:0] t1_len = (vstdl_f && !atn && !first_byte) ? 4'd3 : (stdl_f ? 4'd6 : 4'd11);
    logic       ev_bo, ev_err;
    // the byte on the lines: a serial poll status, or the Data Out register
    wire [7:0] src_byte = (spms && tads) ? {spr[7], spr[6] || rsv2_f, spr[5:0]} : dor;
    always_ff @(posedge clk) begin
        ev_bo <= 1'b0; ev_err <= 1'b0;
        if (rst || swrst) begin
            sh <= SH_IDS; t1 <= '0; first_byte <= 1'b1; nba <= 1'b0; eoi_send <= 1'b0; feoi_f <= 1'b0;
            if (rst) dor <= 8'h00;
        end else begin
            if (w_dor) begin dor <= din; nba <= 1'b1; eoi_send <= feoi_f; feoi_f <= 1'b0; end
            if (aux(A_FEOI)) feoi_f <= 1'b1;
            if (aux(A_NBAF)) nba <= 1'b0;
            unique case (sh)
                SH_IDS: if (sh_on) begin sh <= SH_GNS; if (!nba) ev_bo <= 1'b1; end
                SH_GNS: if (!sh_on) sh <= SH_IDS;
                        else if (nba || (spms && tads)) begin sh <= SH_DYS; t1 <= '0; end
                SH_DYS: if (!sh_on) sh <= SH_IDS;
                        else if (tick) begin
                            if (t1 + 4'd1 >= t1_len) begin
                                // nobody is there to accept: ERR (p.2-4)
                                if (!nrfd && !ndac) begin sh <= SH_ERS; ev_err <= 1'b1; end
                                else if (!nrfd) sh <= SH_TRS;
                            end else t1 <= t1 + 4'd1;
                        end
                SH_TRS: if (!sh_on) sh <= SH_IDS;
                        else if (!ndac) begin
                            sh <= SH_WNS; nba <= 1'b0; first_byte <= 1'b0;
                        end
                SH_WNS: if (!sh_on) sh <= SH_IDS;
                        else begin sh <= SH_GNS; ev_bo <= !(spms && tads); end
                SH_ERS: if (!sh_on) sh <= SH_IDS;
                        else if (nrfd || ndac) sh <= SH_DYS;
                default: sh <= SH_IDS;
            endcase
            if (!sh_on) first_byte <= 1'b1;
        end
    end
    assign dav_out = sh == SH_TRS;
    // the source drives the data lines from the delay state on; a parallel
    // poll response puts the configured bit out while ATN and EOI are both
    // true (IDY)
    wire sourcing = sh == SH_DYS || sh == SH_TRS || sh == SH_ERS;
    assign dio_out = (sourcing ? src_byte : 8'h00) | ((atn && eoi && !rpp_f) ? ppr : 8'h00);
    assign eoi_out = (sourcing && eoi_send && !atn) || (rpp_f && cst == C_ACS);

    // ---- the serial poll's SPAS interrupt (p.2-3): the status byte sent ----
    logic ev_spas;
    always_ff @(posedge clk) begin
        ev_spas <= 1'b0;
        spas_st <= rst || swrst ? 1'b0 : (spms && tads);
        if (!(rst || swrst) && spms && tads && sh == SH_TRS && !ndac && (spr[6] || rsv2_f))
            ev_spas <= 1'b1;
    end
    // rsv2 is cleared once its status byte has been sent (p.2-9)
    // (handled with the feature bits: cleared on the SPAS event)

    // ---- the other management lines -----------------------------------------
    assign atn_out = cst == C_ACS;
    assign ifc_out = sic_f;
    assign ren_out = sre_f;
    assign srq_out = !swrst && (spr[6] || rsv2_f) && !(spms && tads);
    logic [2:0] trc;
    always_ff @(posedge clk)
        if (rst) trc <= '0;
        else if (aux(A_FGET) && !a_cs) trc <= 3'd5;
        else if (tick && trc != '0) trc <= trc - 3'd1;
    assign tr = fget_f || trc != '0 || (dac_hold && lads);

    // ---- DMA request and the talk enable ------------------------------------
    // ACCRQ is set by (BO . /CACS + BI) and reset by swrst, reading Data In,
    // writing Data Out and ACCGR (p.2-11, section 2.2); reading Int Status 0
    // leaves it. Set by the events, so a BO left over at the end of a DMA
    // read sequence leaves it asserted only if the event came after ACCGR.
    logic accrq_r;
    always_ff @(posedge clk) begin
        if (rst || swrst) accrq_r <= 1'b0;
        else begin
            if (r_dir || w_dor || dma_gr) accrq_r <= 1'b0;
            if (ev_bi || (ev_bo && cst != C_ACS)) accrq_r <= 1'b1;
        end
    end
    assign accrq = accrq_r;
    // TE = (CACS + TACS + EOI . ATN . (CIDS + CADS)) . /swrst (p.2-14); TACS
    // here includes SPAS and the parallel poll response is the third term.
    // CADS is not modelled, so idle is CIDS alone.
    assign te = !swrst && (cst == C_ACS || tacs || (eoi && atn && cst == C_IDS));

    // ---- the interrupt status registers (p.2-2..2-4) ------------------------
    logic [5:0] isr0;                // BI BO END SPAS RLC MAC (bits 5..0)
    logic [7:0] isr1;                // GET ERR UNC APT DCAS MA SRQ IFC
    logic       srq_q, ifc_q;
    always_ff @(posedge clk) begin
        srq_q <= srq; ifc_q <= ext_ifc;
        if (rst || swrst) begin
            isr0 <= '0; isr1 <= '0;
        end else begin
            // a read clears; an event in the same clock is kept (p.2-2)
            isr0 <= (r_isr0 ? 6'd0 : isr0) |
                    {ev_bi, ev_bo, ev_end, ev_spas, ev_rlc, ev_mac};
            if (r_dir) isr0[5] <= ev_bi;           // BI cleared by reading Data In
            if (w_dor) isr0[4] <= 1'b0;            // BO cleared by writing Data Out
            isr1 <= (r_isr1 ? 8'd0 : isr1) |
                    {ev_get, ev_err, ev_unc, 1'b0, ev_dcas, ev_ma,
                     srq && !srq_q && cic, ext_ifc && !ifc_q && !sic_f};
        end
    end
    wire int0 = |(isr0 & imr0[5:0]);
    wire int1 = |(isr1 & imr1);
    assign int_pull = !dai_f && (int0 || int1);

    // ---- read data --------------------------------------------------------
    always_comb begin
        dout = 8'h00;
        unique case (rs)
            3'd0: dout = {int0, int1, isr0};
            3'd1: dout = isr1;
            3'd2: dout = {rem, llo, atn, lpas, tpas, lads, tads, ulpa};
            3'd3: dout = {atn, dav, ndac, nrfd, eoi, srq, ifc && !sic_f, ren};
            3'd6: dout = rpp_f ? dio : cpt;
            3'd7: dout = dir;
            default: dout = 8'h00;
        endcase
    end
    assign dout_oe = cs && rd && rs != 3'd4 && rs != 3'd5;
    // (Int Mask 0's top two bits face INT0 and INT1, which are not storage bits)
    wire _unused = &{1'b0, adr[7], shdw_f, spas_st, imr0[7:6], 1'b0};
endmodule

`default_nettype wire
