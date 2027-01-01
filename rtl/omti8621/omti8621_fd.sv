// omti8621_fd.sv - the floppy half of the SMS OMTI 8621 board: the host
// registers of a uPD765-class controller (FDC765 behind an SMC 9229 data
// separator, Technical Reference 008778-03 p. 5-7), worked entirely by the
// host, and the 765's command set, with the disk behind it played by an
// image port.
//
// The board's floppy section is NOT driven by the board's Z8 firmware and
// has no OMTI command block: the host talks to a 765 directly (SMS OMTI
// 8000 Series AT Reference 3001241 rev D, section 4.4 pp. 4-5..4-7 and
// section 6 pp. 6-1..6-7). Its five registers at the base W7 chooses
// ($3F0, or $370; Table 2-1 p. 2-3) are, by A2..A0:
//
//   2  write  DOR  digital output: 5 motor B, 4 motor A, 3 interrupts and
//                  DMA enable, 2 reset when 0, 0 drive select (A = 0)
//   4  read   MSR  main status: 7 RQM, 6 DIO, 5 non-DMA, 4 busy, 1..0
//                  drives B and A seeking
//   5  r/w    DATA the 765's data register: command, data and result bytes
//   6  write  ACR  additional control: precompensation 2..0, pins 2, 4, 6
//   7  read   DIR  digital input: bit 7 is the diskette change pin
//      write  DCR  diskette control: bits 1..0 the data rate
//
// (A2..A0 = 0, 1 and 3 are not answered.) Every register clears on RESET
// DRV. IRQ6 and DRQ2 are the AT channel's floppy pair (Domain Engineering
// Handbook p. 12-23 and p. 12-26).
//
// The commands are those of section 6: READ DATA, FORMAT A TRACK, the
// three SCANs, RECALIBRATE, SENSE INTERRUPT STATUS, SPECIFY, SENSE DRIVE
// STATUS, SEEK and INVALID, plus the ones section 6 leaves out but a 765
// has and the Technical Reference says the board does ("capable of writing
// a 96-TPI floppy disk", p. 5-3): WRITE DATA, WRITE DELETED DATA, READ
// DELETED DATA and READ ID. READ A TRACK is not modelled (it is invalid
// here). The execution is sector-level: the model does not clock the
// MFM stream, it asks the IMAGE port for one sector at a time and moves
// the bytes between that port and the host by DMA (-DACK2, T/C) or by
// programmed I/O (the SPECIFY non-DMA bit). Result bytes and their
// status bits are the 765's (Intel 8272A data sheet, Tables 7-12, for
// everything the SMS manual only names).
//
// THE IMAGE PORT mirrors the fixed-disk side (omti8621.sv): a request
// held until its ack, then a response, then the bytes one at a time.
//   fd_cmd_valid / fd_cmd_ack   the request: fd_op, fd_unit, fd_mf,
//       the drive's present cylinder fd_cyl and head fd_head, the ID the
//       host asked for fd_c/h/r/n, fd_len = bytes of the data field
//       (128 << N), fd_first / fd_fill / fd_sc for FORMAT, fd_rate
//   fd_rsp_ready / fd_rsp_valid the answer: fd_rsp_code (0 ok, 1 sector
//       not found, 2 ID CRC, 3 data CRC, 4 no ID mark on the track, 5 no
//       data mark, 6 write protected), fd_rsp_del (a deleted data mark),
//       fd_rsp_wc / fd_rsp_bc (an ID with another cylinder, or cylinder
//       $FF, was seen: ST2 WC and BC) and the ID fd_rsp_c/h/r/n (READ ID)
//   fd_di_*  READ, SCAN: the sector's bytes, in order
//   fd_do_*  WRITE, WRITE DELETED: the bytes to store; a host that stops
//            early (T/C) has the rest of the field filled with 00
// Ops: 0 READ (either mark; the answer says which), 1 WRITE, 2 WRITE
// DELETED, 3 READ ID (the next ID under the head), 4 FORMAT one sector
// (the ID is the host's; fd_first is the first of the track: erase it).
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module omti8621_fd #(
    parameter int unsigned STEP_TICKS = 1      // ticks per step pulse
) (
    input  var logic         clk,
    input  var logic         rst,          // RESET DRV
    input  var logic         tick,

    // AT bus, decoded to the floppy block
    input  var logic         cs,
    input  var logic [2:0]   addr,         // SA2..SA0
    input  var logic         rd,           // one clock per -IOR cycle
    input  var logic         wr,           // one clock per -IOW cycle
    input  var logic [7:0]   din,
    output var logic [7:0]   dout,
    output var logic         dout_oe,
    output var logic         irq,          // IRQ6
    output var logic         drq,          // DRQ2
    input  var logic         dack,         // -DACK2 asserted: rd/wr is a DMA cycle
    input  var logic         tc,           // T/C, valid with a DMA cycle

    // the drives
    input  var logic [1:0]   drv_present,  // a drive (and a disk) in unit 0 / 1
    input  var logic [1:0]   drv_wp,
    input  var logic [1:0]   drv_2s,       // the disk is two-sided
    input  var logic [1:0]   drv_dchg,     // diskette change, per drive
    output var logic [7:0]   dor,          // as written: motors, drive select
    output var logic [7:0]   acr,
    output var logic [7:0]   dcr,

    // the image port
    output var logic         fd_cmd_valid,
    output var logic [2:0]   fd_op,
    output var logic [1:0]   fd_unit,
    output var logic         fd_mf,
    output var logic [1:0]   fd_rate,
    output var logic [7:0]   fd_cyl,
    output var logic         fd_head,
    output var logic [7:0]   fd_c,
    output var logic [7:0]   fd_h,
    output var logic [7:0]   fd_r,
    output var logic [7:0]   fd_n,
    output var logic [15:0]  fd_len,
    output var logic         fd_first,
    output var logic [7:0]   fd_fill,
    output var logic [7:0]   fd_sc,
    input  var logic         fd_cmd_ack,
    output var logic         fd_rsp_ready,
    input  var logic         fd_rsp_valid,
    input  var logic [2:0]   fd_rsp_code,
    input  var logic         fd_rsp_del,
    input  var logic         fd_rsp_wc,
    input  var logic         fd_rsp_bc,
    input  var logic [7:0]   fd_rsp_c,
    input  var logic [7:0]   fd_rsp_h,
    input  var logic [7:0]   fd_rsp_r,
    input  var logic [7:0]   fd_rsp_n,
    input  var logic         fd_di_valid,
    input  var logic [7:0]   fd_di_byte,
    output var logic         fd_di_ready,
    output var logic         fd_do_valid,
    output var logic [7:0]   fd_do_byte,
    input  var logic         fd_do_ready,

    output var logic         busy          // MSR bit 4: a command is in progress
);

    // ---- the 765's commands (low five bits; Table 4 of the 8272A sheet) ---
    localparam logic [4:0] C_RD    = 5'h06, C_RDDEL = 5'h0c, C_WR    = 5'h05,
                           C_WRDEL = 5'h09, C_RDID  = 5'h0a, C_FMT   = 5'h0d,
                           C_SCEQ  = 5'h11, C_SCLE  = 5'h19, C_SCHE  = 5'h1d,
                           C_RECAL = 5'h07, C_SEEK  = 5'h0f, C_SENSEI = 5'h08,
                           C_SPEC  = 5'h03, C_SENSED = 5'h04;
    // the image port's ops
    localparam logic [2:0] I_READ = 3'd0, I_WRITE = 3'd1, I_WRDEL = 3'd2,
                           I_RDID = 3'd3, I_FORMAT = 3'd4;
    // the image port's answers
    localparam logic [2:0] R_OK = 3'd0, R_ND = 3'd1, R_IDCRC = 3'd2,
                           R_DCRC = 3'd3, R_NOID = 3'd4, R_NODAM = 3'd5,
                           R_WP = 3'd6;

    typedef enum logic [3:0] {
        F_RST, F_CMD, F_DEC, F_ISSUE, F_WRSP, F_XFER, F_FID, F_NEXT, F_RES
    } st_t;

    st_t         st;
    logic [7:0]  dor_q, acr_q, dcr_q;
    logic [7:0]  cb [0:8];                 // the command bytes
    logic [3:0]  idx;                      // command bytes taken
    logic [4:0]  xop;                      // the executing command
    logic [7:0]  rc, rh, rr, rn;           // the ID being worked on
    logic        phd;                      // the head on the drive
    logic [7:0]  res [0:6];
    logic [2:0]  res_n, res_i;
    logic        data_irq;
    logic        nd;                       // SPECIFY: non-DMA
    logic [7:0]  specify1, specify2;       // SRT/HUT, HLT/ND (stored, unused)
    // image request
    logic [2:0]  o_op;
    logic [7:0]  o_c, o_h, o_r, o_n;
    logic [15:0] o_len;
    logic        o_first;
    // the byte pump
    logic        xdir;                     // 0: image to host, 1: host to image
    logic [15:0] len, hlen, icnt, hcnt;
    logic        xfull;
    logic [7:0]  xb;
    logic        tc_seen, skip, cm;
    logic [1:0]  sdiff;                    // SCAN: first differing byte: 1 FDD low, 2 FDD high
    // FORMAT
    logic [7:0]  fmt_left;
    logic [2:0]  fid_i;
    logic [7:0]  fid [0:3];
    logic        fmt_first;
    // per unit: the head, the stepper, the interrupt causes
    logic [7:0]  pcn [0:3];
    logic [7:0]  tgt [0:3];
    logic [3:0]  seek_act, is_recal, seek_hd;
    logic [7:0]  rsteps [0:3];
    logic [15:0] sdly [0:3];
    logic [3:0]  pend_se, pend_rc;
    logic [7:0]  pend_st0 [0:3];
    logic [1:0]  pres_q;

    wire [1:0] us  = cb[1][1:0];
    wire       mt  = cb[0][7];
    wire       mf  = cb[0][6];
    wire       sk  = cb[0][5];
    wire [4:0] op5 = cb[0][4:0];

    // ---- unit status -------------------------------------------------------
    function automatic logic present(input logic [1:0] u);
        present = (u == 2'd0) ? drv_present[0] : (u == 2'd1) ? drv_present[1] : 1'b0;
    endfunction
    function automatic logic ready(input logic [1:0] u);
        ready = (u == 2'd0) ? (drv_present[0] && dor_q[4]) :
                (u == 2'd1) ? (drv_present[1] && dor_q[5]) : 1'b0;
    endfunction
    function automatic logic wprot(input logic [1:0] u);
        wprot = (u == 2'd0) ? drv_wp[0] : (u == 2'd1) ? drv_wp[1] : 1'b0;
    endfunction
    function automatic logic twoside(input logic [1:0] u);
        twoside = (u == 2'd0) ? drv_2s[0] : (u == 2'd1) ? drv_2s[1] : 1'b0;
    endfunction

    function automatic logic [4:0] ncmd_bytes(input logic [4:0] o);
        unique case (o)
        C_RD, C_RDDEL, C_WR, C_WRDEL, C_SCEQ, C_SCLE, C_SCHE: ncmd_bytes = 5'd9;
        C_RDID, C_RECAL, C_SENSED: ncmd_bytes = 5'd2;
        C_FMT:                    ncmd_bytes = 5'd6;
        C_SEEK, C_SPEC:           ncmd_bytes = 5'd3;
        default:                  ncmd_bytes = 5'd1;     // SENSE INTERRUPT, invalid
        endcase
    endfunction

    function automatic logic [15:0] size_of(input logic [7:0] n);
        size_of = 16'd128 << ((n > 8'd7) ? 3'd7 : n[2:0]);
    endfunction

    wire is_scan = (xop == C_SCEQ) || (xop == C_SCLE) || (xop == C_SCHE);
    wire is_wr   = (xop == C_WR) || (xop == C_WRDEL);
    // start_cmd runs in F_DEC with xop already loaded there


    // ---- the registers ------------------------------------------------------
    wire in_rst = (st == F_RST);
    logic rqm, dio, ndm;
    wire  host_on = (hcnt != hlen) && !tc_seen && !skip;
    always_comb begin
        rqm = 1'b0; dio = 1'b0; ndm = 1'b0;
        unique case (st)
        F_CMD: rqm = 1'b1;
        F_RES: begin rqm = 1'b1; dio = 1'b1; end
        F_XFER: if (nd) begin
            ndm = 1'b1;
            if (!xdir) begin dio = 1'b1; rqm = xfull; end
            else rqm = host_on && !xfull;
        end
        F_FID: if (nd) begin ndm = 1'b1; rqm = 1'b1; end
        default: ;
        endcase
    end
    wire [7:0] msr = {rqm, dio, ndm, busy, 2'b00, seek_act[1:0]};

    assign busy = (st != F_RST) && !((st == F_CMD) && (idx == 4'd0));
    assign dor  = dor_q;
    assign acr  = acr_q;
    assign dcr  = dcr_q;

    // ---- the host bus -------------------------------------------------------
    wire p_rd = cs && !dack && rd;
    wire p_wr = cs && !dack && wr;
    wire d_rd = dack && rd;
    wire d_wr = dack && wr;
    wire a_dor  = (addr == 3'd2);
    wire a_msr  = (addr == 3'd4);
    wire a_data = (addr == 3'd5);
    wire a_acr  = (addr == 3'd6);
    wire a_dir  = (addr == 3'd7);

    // the pins: DRQ2 while a byte wants a DMA cycle
    wire xf_want  = (st == F_XFER) && (xdir ? (host_on && !xfull) : xfull);
    assign drq = dor_q[3] && !nd && (xf_want || (st == F_FID));

    wire x_take = (st == F_XFER) && !xdir && xfull &&
                  ((p_rd && a_data && nd) || (d_rd && drq));
    wire x_give = (st == F_XFER) && xdir && host_on && !xfull &&
                  ((p_wr && a_data && nd) || (d_wr && drq));
    wire f_give = (st == F_FID) && ((p_wr && a_data && nd) || (d_wr && drq));
    wire c_give = (st == F_CMD) && p_wr && a_data && !in_rst;
    wire r_take = (st == F_RES) && p_rd && a_data;
    wire dma_cyc = (x_take || x_give);

    always_comb begin
        dout = 8'hff;
        dout_oe = 1'b0;
        if (d_rd) begin
            dout = xb;
            dout_oe = 1'b1;
        end else if (p_rd) begin
            if (a_msr)  begin dout = in_rst ? 8'h00 : msr; dout_oe = 1'b1; end
            else if (a_data) begin
                dout_oe = 1'b1;
                if (st == F_RES)  dout = res[res_i];
                else if (st == F_XFER && !xdir) dout = xb;
            end
            else if (a_dir) begin dout = {(dor_q[0] ? drv_dchg[1] : drv_dchg[0]), 7'h00}; dout_oe = 1'b1; end
        end
    end

    assign irq = dor_q[3] && (data_irq || (pend_se != 4'd0) || (pend_rc != 4'd0));

    // ---- the image port -----------------------------------------------------
    assign fd_op    = o_op;
    assign fd_unit  = us;
    assign fd_mf    = mf;
    assign fd_rate  = dcr_q[1:0];
    assign fd_cyl   = pcn[us];
    assign fd_head  = phd;
    assign fd_c     = o_c;
    assign fd_h     = o_h;
    assign fd_r     = o_r;
    assign fd_n     = o_n;
    assign fd_len   = o_len;
    assign fd_first = o_first;
    assign fd_fill  = cb[5];
    assign fd_sc    = cb[3];
    assign fd_rsp_ready = (st == F_WRSP);
    assign fd_di_ready  = (st == F_XFER) && (icnt != len) &&
                          (is_scan ? (xfull || !host_on) : (!xdir && !xfull));
    assign fd_do_valid  = (st == F_XFER) && xdir && !is_scan && (icnt != len) && (xfull || !host_on);
    assign fd_do_byte   = xfull ? xb : 8'h00;

    // ---- ID after a sector (8272A Table 8) ------------------------------------
    function automatic logic [7:0] id_c(input logic [7:0] c, input logic h0,
                                        input logic m, input logic final_s);
        id_c = (final_s && (!m || h0)) ? c + 8'd1 : c;
    endfunction
    function automatic logic [7:0] id_h(input logic [7:0] h, input logic m, input logic final_s);
        id_h = (final_s && m) ? {h[7:1], ~h[0]} : h;
    endfunction
    function automatic logic [7:0] id_r(input logic [7:0] r, input logic final_s);
        id_r = final_s ? 8'd1 : r + 8'd1;
    endfunction

    // ---- results ------------------------------------------------------------
    wire [5:0] st0_base = {3'b000, phd, us};

    // a result of seven bytes for a data command
    task automatic put7(input logic [1:0] ic, input logic [7:0] s1, input logic [7:0] s2,
                        input logic [7:0] c, input logic [7:0] h, input logic [7:0] r,
                        input logic [7:0] n);
        res[0] <= {ic, st0_base};
        res[1] <= s1; res[2] <= s2;
        res[3] <= c;  res[4] <= h; res[5] <= r; res[6] <= n;
        res_n <= 3'd7; res_i <= 3'd0;
        st <= F_RES;
        data_irq <= 1'b1;
    endtask

    // the sector is over: the ID the result reports, and the way it ended
    task automatic end_cmd(input logic [1:0] ic, input logic [7:0] s1, input logic [7:0] s2,
                           input logic final_s);
        put7(ic, s1, s2, id_c(rc, rh[0], mt, final_s), id_h(rh, mt, final_s),
             id_r(rr, final_s), rn);
    endtask

    // the image answered with an error
    task automatic fail_img(input logic [2:0] code);
        logic [7:0] s1, s2;
        unique case (code)
        R_ND:    begin s1 = 8'h04; s2 = {3'b000, fd_rsp_wc, 2'b00, fd_rsp_bc, 1'b0}; end
        R_IDCRC: begin s1 = 8'h20; s2 = 8'h00; end
        R_DCRC:  begin s1 = 8'h20; s2 = 8'h20; end
        R_NOID:  begin s1 = (xop == C_RDID) ? 8'h05 : 8'h01; s2 = 8'h00; end
        R_NODAM: begin s1 = 8'h01; s2 = 8'h01; end
        R_WP:    begin s1 = 8'h02; s2 = 8'h00; end   // write protected: NW
        default: begin s1 = 8'h01; s2 = 8'h00; end
        endcase
        put7(2'b01, s1, s2, rc, rh, rr, rn);
    endtask

    task automatic issue(input logic [2:0] op, input logic [7:0] c, input logic [7:0] h,
                         input logic [7:0] r, input logic [7:0] n, input logic [15:0] l);
        o_op <= op; o_c <= c; o_h <= h; o_r <= r; o_n <= n; o_len <= l;
        fd_cmd_valid <= 1'b1;
        st <= F_ISSUE;
    endtask

    // start a sector of a data transfer at the working ID
    task automatic sector_req(input logic [7:0] c, input logic [7:0] h,
                              input logic [7:0] r, input logic [7:0] n);
        logic [15:0] l;
        l = size_of(n);
        len <= l;
        hlen <= (n == 8'd0) ? ((cb[8] > 8'd128) ? 16'd128 : {8'h00, cb[8]}) : l;
        icnt <= 16'd0; hcnt <= 16'd0;
        xfull <= 1'b0;
        skip <= 1'b0;
        sdiff <= 2'd0;
        xdir <= is_wr || is_scan;
        issue(is_wr ? ((xop == C_WRDEL) ? I_WRDEL : I_WRITE) : I_READ, c, h, r, n, l);
    endtask

    // a command byte completes the command
    task automatic start_cmd();
        logic [1:0] u;
        logic [7:0] idc, idh, idr, idn;
        u = cb[1][1:0];
        // the ID a result reports when nothing was read: the command's own
        // for the transfers; READ ID and FORMAT have none (unverified: zeros,
        // and FORMAT's N)
        idc = (op5 == C_RDID || op5 == C_FMT) ? 8'h00 : cb[2];
        idh = (op5 == C_RDID || op5 == C_FMT) ? 8'h00 : cb[3];
        idr = (op5 == C_RDID || op5 == C_FMT) ? 8'h00 : cb[4];
        idn = (op5 == C_FMT) ? cb[2] : (op5 == C_RDID) ? 8'h00 : cb[5];
        tc_seen <= 1'b0; cm <= 1'b0; skip <= 1'b0;
        rc <= idc; rh <= idh; rr <= idr; rn <= idn;
        phd <= cb[1][2];
        unique case (op5)
        C_RD, C_RDDEL, C_WR, C_WRDEL, C_SCEQ, C_SCLE, C_SCHE, C_RDID, C_FMT: begin
            if (!ready(u) || (cb[1][2] && !twoside(u))) begin
                // not ready (8272A ST0 bit 3), or side 1 of a one-sided drive
                res[0] <= {2'b01, 2'b00, 1'b1, cb[1][2], u};
                res[1] <= 8'h00; res[2] <= 8'h00;
                res[3] <= idc; res[4] <= idh; res[5] <= idr; res[6] <= idn;
                res_n <= 3'd7; res_i <= 3'd0;
                st <= F_RES; data_irq <= 1'b1;
            end else if ((op5 == C_WR || op5 == C_WRDEL || op5 == C_FMT) && wprot(u)) begin
                res[0] <= {2'b01, 3'b000, cb[1][2], u};
                res[1] <= 8'h02; res[2] <= 8'h00;
                res[3] <= idc; res[4] <= idh; res[5] <= idr; res[6] <= idn;
                res_n <= 3'd7; res_i <= 3'd0;
                st <= F_RES; data_irq <= 1'b1;
            end else if (op5 == C_RDID) begin
                issue(I_RDID, cb[2], cb[3], cb[4], cb[5], 16'd0);
            end else if (op5 == C_FMT) begin
                fmt_left <= cb[3];
                fmt_first <= 1'b1;
                fid_i <= 3'd0;
                if (cb[3] == 8'd0) begin
                    res[0] <= {2'b00, 3'b000, cb[1][2], u};
                    res[1] <= 8'h00; res[2] <= 8'h00;
                    res[3] <= 8'h00; res[4] <= 8'h00; res[5] <= 8'h00; res[6] <= cb[2];
                    res_n <= 3'd7; res_i <= 3'd0;
                    st <= F_RES; data_irq <= 1'b1;
                end else
                    st <= F_FID;
            end else begin
                sector_req(cb[2], cb[3], cb[4], cb[5]);
            end
        end
        C_RECAL, C_SEEK: begin
            // no result phase: the end of the seek is an interrupt
            seek_act[u] <= 1'b1;
            is_recal[u] <= (op5 == C_RECAL);
            seek_hd[u]  <= cb[1][2];
            tgt[u] <= cb[2];
            rsteps[u] <= 8'd0;
            sdly[u] <= 16'd0;
            st <= F_CMD;
        end
        C_SENSEI: begin
            // the lowest unit with something pending
            if (pend_rc != 4'd0 || pend_se != 4'd0) begin
                logic [1:0] k;
                k = 2'd0;
                for (int q = 3; q >= 0; q--)
                    if (pend_rc[q] || pend_se[q]) k = 2'(q);
                if (pend_se[k]) begin
                    res[0] <= pend_st0[k];
                    pend_se[k] <= 1'b0;
                end else begin
                    res[0] <= {2'b11, 3'b000, 1'b0, k};
                    pend_rc[k] <= 1'b0;
                end
                res[1] <= pcn[k];
                res_n <= 3'd2;
            end else begin
                res[0] <= 8'h80;
                res_n <= 3'd1;
            end
            res_i <= 3'd0;
            st <= F_RES;
        end
        C_SPEC: begin
            specify1 <= cb[1]; specify2 <= cb[2];
            nd <= cb[2][0];
            st <= F_CMD;
        end
        C_SENSED: begin
            res[0] <= {1'b0, wprot(u), ready(u), (present(u) && pcn[u] == 8'd0),
                       twoside(u), cb[1][2], u};
            res_n <= 3'd1; res_i <= 3'd0;
            st <= F_RES;
        end
        default: begin
            // INVALID: ST0 = 80h, no interrupt (8272A "Invalid")
            res[0] <= 8'h80;
            res_n <= 3'd1; res_i <= 3'd0;
            st <= F_RES;
        end
        endcase
    endtask

    // ---- the machine ----------------------------------------------------------
    always_ff @(posedge clk) begin
        pres_q <= drv_present;
        if (rst) begin
            st <= F_RST;
            dor_q <= 8'h00; acr_q <= 8'h00; dcr_q <= 8'h00;
            idx <= 4'd0; res_n <= 3'd0; res_i <= 3'd0;
            data_irq <= 1'b0; nd <= 1'b0;
            specify1 <= 8'h00; specify2 <= 8'h00;
            fd_cmd_valid <= 1'b0;
            xfull <= 1'b0; xb <= 8'h00; xdir <= 1'b0;
            seek_act <= 4'd0; is_recal <= 4'd0; seek_hd <= 4'd0;
            pend_se <= 4'd0; pend_rc <= 4'd0;
            for (int u = 0; u < 4; u++) begin
                pcn[u] <= 8'd0; tgt[u] <= 8'd0; rsteps[u] <= 8'd0;
                sdly[u] <= 16'd0; pend_st0[u] <= 8'h00;
            end
            xop <= 5'd0; phd <= 1'b0;
            rc <= 8'd0; rh <= 8'd0; rr <= 8'd0; rn <= 8'd0;
            o_op <= 3'd0; o_c <= 8'd0; o_h <= 8'd0; o_r <= 8'd0; o_n <= 8'd0;
            o_len <= 16'd0; o_first <= 1'b0;
            len <= 16'd0; hlen <= 16'd0; icnt <= 16'd0; hcnt <= 16'd0;
            tc_seen <= 1'b0; skip <= 1'b0; cm <= 1'b0; sdiff <= 2'd0;
            fmt_left <= 8'd0; fid_i <= 3'd0; fmt_first <= 1'b0;
            for (int i = 0; i < 9; i++) cb[i] <= 8'h00;
            for (int i = 0; i < 7; i++) res[i] <= 8'h00;
            for (int i = 0; i < 4; i++) fid[i] <= 8'h00;
        end else begin
            // a ready change while idle: a door opened or closed
            if (!in_rst) begin
                if (pres_q[0] != drv_present[0]) pend_rc[0] <= 1'b1;
                if (pres_q[1] != drv_present[1]) pend_rc[1] <= 1'b1;
            end

            unique case (st)
            F_RST: ;

            F_CMD: if (c_give) begin
                data_irq <= 1'b0;
                cb[idx] <= din;
                if (idx == 4'd0) xop <= din[4:0];
                if ((5'(idx) + 5'd1) == ncmd_bytes((idx == 4'd0) ? din[4:0] : xop)) begin
                    idx <= 4'd0;
                    st <= F_DEC;
                end else
                    idx <= idx + 4'd1;
            end

            // the command bytes are in: decode and start
            F_DEC: start_cmd();

            F_ISSUE: if (fd_cmd_ack) begin
                fd_cmd_valid <= 1'b0;
                st <= F_WRSP;
            end

            F_WRSP: if (fd_rsp_valid) begin
                if (o_op == I_RDID) begin
                    if (fd_rsp_code == R_OK)
                        put7(2'b00, 8'h00, 8'h00, fd_rsp_c, fd_rsp_h, fd_rsp_r, fd_rsp_n);
                    else
                        fail_img(fd_rsp_code);
                end else if (o_op == I_FORMAT) begin
                    if (fd_rsp_code == R_OK) begin
                        fmt_first <= 1'b0;
                        fmt_left <= fmt_left - 8'd1;
                        fid_i <= 3'd0;
                        if (fmt_left == 8'd1)
                            put7(2'b00, 8'h00, 8'h00, o_c, o_h, o_r + 8'd1, o_n);
                        else
                            st <= F_FID;
                    end else
                        put7(2'b01, 8'h01, 8'h00, o_c, o_h, o_r, o_n);
                end else if (fd_rsp_code != R_OK) begin
                    fail_img(fd_rsp_code);
                end else begin
                    // a data mark other than the one the command wants
                    if (o_op == I_READ && fd_rsp_del != (xop == C_RDDEL)) begin
                        if (sk) skip <= 1'b1;
                        else    cm <= 1'b1;
                    end
                    if (o_op != I_READ && 1'b0) cm <= 1'b0;
                    st <= F_XFER;
                    if (nd && xdir) data_irq <= 1'b1;
                end
            end

            F_XFER: begin
                // the host's side of the byte pump
                if (!xdir) begin
                    if (x_take) begin
                        xfull <= 1'b0;
                        if (d_rd && tc) tc_seen <= 1'b1;
                    end
                    if (fd_di_valid && fd_di_ready) begin
                        icnt <= icnt + 16'd1;
                        if (host_on) begin
                            xb <= fd_di_byte;
                            xfull <= 1'b1;
                            hcnt <= hcnt + 16'd1;
                            if (nd) data_irq <= 1'b1;
                        end
                    end
                    if (icnt == len && !xfull) st <= F_NEXT;
                end else if (!is_scan) begin
                    if (x_give) begin
                        xb <= din;
                        xfull <= 1'b1;
                        hcnt <= hcnt + 16'd1;
                        if (d_wr && tc) tc_seen <= 1'b1;
                    end
                    if (fd_do_valid && fd_do_ready) begin
                        icnt <= icnt + 16'd1;
                        xfull <= 1'b0;
                        if (nd && host_on) data_irq <= 1'b1;
                    end
                    if (icnt == len) st <= F_NEXT;
                end else begin
                    // SCAN: the host's byte against the disk's
                    if (x_give) begin
                        xb <= din;
                        xfull <= 1'b1;
                        hcnt <= hcnt + 16'd1;
                        if (d_wr && tc) tc_seen <= 1'b1;
                    end
                    if (fd_di_valid && fd_di_ready) begin
                        icnt <= icnt + 16'd1;
                        if (xfull) begin
                            xfull <= 1'b0;
                            if (sdiff == 2'd0 && fd_di_byte != xb)
                                sdiff <= (fd_di_byte < xb) ? 2'd1 : 2'd2;
                            if (nd && host_on) data_irq <= 1'b1;
                        end
                    end
                    if (icnt == len) st <= F_NEXT;
                end
                if (nd && x_take) data_irq <= 1'b0;
                if (nd && x_give) data_irq <= 1'b0;
            end

            F_FID: if (f_give) begin
                fid[fid_i[1:0]] <= din;
                data_irq <= 1'b0;
                if (fid_i == 3'd3) begin
                    fid_i <= 3'd0;
                    o_first <= fmt_first;
                    o_c <= fid[0]; o_h <= fid[1]; o_r <= fid[2]; o_n <= din;
                    o_op <= I_FORMAT;
                    o_len <= size_of(cb[2]);
                    fd_cmd_valid <= 1'b1;
                    st <= F_ISSUE;
                end else begin
                    fid_i <= fid_i + 3'd1;
                    if (nd) data_irq <= 1'b1;
                end
            end

            F_NEXT: begin : nxt
                logic final_s, sat;
                logic [7:0] nr;
                final_s = (rr == cb[6]);
                sat = 1'b0;
                if (is_scan)
                    sat = (xop == C_SCEQ) ? (sdiff == 2'd0) :
                          (xop == C_SCLE) ? (sdiff != 2'd2) : (sdiff != 2'd1);
                nr = (is_scan && cb[8] == 8'd2) ? rr + 8'd2 : rr + 8'd1;
                if (cm)
                    end_cmd(2'b00, 8'h00, 8'h40, final_s);
                else if (is_scan && sat)
                    end_cmd(2'b00, 8'h00, (sdiff == 2'd0) ? 8'h08 : 8'h00, final_s);
                else if (tc_seen)
                    end_cmd(2'b00, 8'h00, 8'h00, final_s);
                else if (final_s && mt && !rh[0]) begin
                    // multi-track: on to side 1, sector 1
                    rh <= {rh[7:1], 1'b1}; rr <= 8'd1; phd <= 1'b1;
                    sector_req(rc, {rh[7:1], 1'b1}, 8'd1, rn);
                end else if (final_s)
                    end_cmd(2'b01, 8'h80, is_scan ? 8'h04 : 8'h00, final_s);
                else begin
                    rr <= nr;
                    sector_req(rc, rh, nr, rn);
                end
            end

            F_RES: if (r_take) begin
                data_irq <= 1'b0;
                if (res_i + 3'd1 == res_n) begin
                    st <= F_CMD;
                    idx <= 4'd0;
                end else
                    res_i <= res_i + 3'd1;
            end
            default: st <= F_CMD;
            endcase

            // ---- the registers that always answer ----
            if (p_wr && a_dor) begin
                dor_q <= din;
                if (!din[2]) begin
                    // the 765 is held in reset
                    st <= F_RST;
                    idx <= 4'd0;
                    fd_cmd_valid <= 1'b0;
                    data_irq <= 1'b0;
                    xfull <= 1'b0;
                    seek_act <= 4'd0;
                    pend_se <= 4'd0; pend_rc <= 4'd0;
                end else if (in_rst) begin
                    // out of reset: every drive's ready line is taken as
                    // changed, which is what a 765's polling reports
                    // (8272A "Polling Feature"): four interrupts
                    st <= F_CMD;
                    idx <= 4'd0;
                    pend_rc <= 4'b1111;
                    pend_se <= 4'd0;
                    nd <= 1'b0;
                end
            end
            if (p_wr && a_acr) acr_q <= din;
            if (p_wr && a_dir) dcr_q <= din;

            // ---- the steppers ----
            for (int u = 0; u < 4; u++) begin
                if (seek_act[u] && tick) begin
                    if (sdly[u] != 16'd0)
                        sdly[u] <= sdly[u] - 16'd1;
                    else begin
                        sdly[u] <= 16'(STEP_TICKS - 1);
                        if (!present(2'(u))) begin
                            // no drive: no track 0, no seek complete
                            seek_act[u] <= 1'b0;
                            pend_se[u] <= 1'b1;
                            pend_st0[u] <= {2'b01, 1'b1, is_recal[u], 1'b0, seek_hd[u], 2'(u)};
                        end else if (is_recal[u]) begin
                            if (pcn[u] == 8'd0) begin
                                seek_act[u] <= 1'b0;
                                pend_se[u] <= 1'b1;
                                pend_st0[u] <= {2'b00, 1'b1, 1'b0, 1'b0, seek_hd[u], 2'(u)};
                            end else if (rsteps[u] == 8'd77) begin
                                // no track 0 after 77 step pulses: equipment check
                                seek_act[u] <= 1'b0;
                                pend_se[u] <= 1'b1;
                                pend_st0[u] <= {2'b01, 1'b1, 1'b1, 1'b0, seek_hd[u], 2'(u)};
                            end else begin
                                pcn[u] <= pcn[u] - 8'd1;
                                rsteps[u] <= rsteps[u] + 8'd1;
                            end
                        end else begin
                            if (pcn[u] == tgt[u]) begin
                                seek_act[u] <= 1'b0;
                                pend_se[u] <= 1'b1;
                                pend_st0[u] <= {2'b00, 1'b1, 1'b0, 1'b0, seek_hd[u], 2'(u)};
                            end else if (pcn[u] < tgt[u])
                                pcn[u] <= pcn[u] + 8'd1;
                            else
                                pcn[u] <= pcn[u] - 8'd1;
                        end
                    end
                end
            end
        end
    end

    wire unused = &{1'b0, specify1, specify2, dma_cyc};

endmodule

`default_nettype wire
