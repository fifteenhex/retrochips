// scsi_target.sv - a SCSI target on the bus pins, whose commands are
// carried out by a host (the board's disk service).
//
// It answers selection for every ID set in `id_mask`, takes message out
// bytes while the initiator holds ATN (IDENTIFY sets the LUN; anything
// it does not handle is answered with MESSAGE REJECT), reads the CDB in
// COMMAND phase with its length from the group code, hands the command
// to the host, runs DATA IN or DATA OUT as the host's response says,
// then STATUS, MESSAGE IN (COMMAND COMPLETE) and bus free. It never
// disconnects, so it never reselects.
//
// Sources: ANSI X3.131-1986 (SCSI-1) for the phases and the REQ/ACK
// handshake as the NCR data sheet's timing diagrams draw it from the
// target side (pages 54-55); the group code lengths from the same data
// sheet (page 35). See doc/scsi_target.md.
//
// Timing: everything waits on the bus at the core clock; only the two
// SCSI delays count `tick`s: SETTLE (bus settle, 400 ns, between a phase
// change and REQ) and DESKEW (data set up before REQ, at least 55 ns).
// The defaults are for `tick` tied high at 77 MHz.
//
// SEL_REQ_DLY (ticks, 0 = none) is the target's own latency between the
// initiator letting go of SEL and the first REQ: the firmware of a
// BlueSCSI or any microcontroller target sets its phase lines in software,
// where the RTL target here does it in SETTLE. It is added to SETTLE and
// changes nothing else. A machine sets it for its tick rate.
//
// Pins: `*_n` are line levels (0 = asserted); `*_pull` = 1 asserts.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module scsi_target #(
    parameter int unsigned SETTLE = 32,
    parameter int unsigned DESKEW = 5,
    parameter int unsigned SEL_REQ_DLY = 0
) (
    input  var logic         clk,
    input  var logic         rst,
    input  var logic         tick,
    input  var logic [7:0]   id_mask,     // the IDs this target answers

    // SCSI bus
    input  var logic [7:0]   db_n,
    input  var logic         dbp_n,
    input  var logic         bsy_n,
    input  var logic         sel_n,
    input  var logic         atn_n,
    input  var logic         req_n,
    input  var logic         ack_n,
    input  var logic         cd_n,
    input  var logic         io_n,
    input  var logic         msg_n,
    input  var logic         rst_n,
    output var logic [7:0]   db_pull,
    output var logic         dbp_pull,
    output var logic         bsy_pull,
    output var logic         sel_pull,    // never: no reselection
    output var logic         atn_pull,    // never: initiator signal
    output var logic         req_pull,
    output var logic         ack_pull,    // never: initiator signal
    output var logic         cd_pull,
    output var logic         io_pull,
    output var logic         msg_pull,
    output var logic         rst_pull,    // never

    // host: the command
    output var logic         cmd_valid,   // held until cmd_ack
    output var logic [2:0]   cmd_id,      // which of our IDs was selected
    output var logic [2:0]   cmd_lun,     // IDENTIFY's LUN, else CDB byte 1 bits 7..5
    output var logic [127:0] cmd_cdb,     // CDB byte 0 in bits 127..120
    output var logic [4:0]   cmd_len,     // 6, 10 or 12
    input  var logic         cmd_ack,
    // host: the response
    output var logic         rsp_ready,   // a response is taken when both are high
    input  var logic         rsp_valid,
    input  var logic [1:0]   rsp_dir,     // 0 none, 1 data in (to initiator), 2 data out
    input  var logic [31:0]  rsp_len,
    input  var logic [7:0]   rsp_status,
    // host: DATA IN bytes
    input  var logic         di_valid,
    input  var logic [7:0]   di_byte,
    output var logic         di_ready,
    // host: DATA OUT bytes
    output var logic         do_valid,
    output var logic [7:0]   do_byte,
    input  var logic         do_ready,

    output var logic         busy,        // connected (BSY asserted by us)
    output var logic         bus_reset    // one clock: RST seen; any command is gone
);

    // ---- inputs, asserted = 1 ---------------------------------------------

    localparam int NIN = 15;
    wire  [NIN-1:0] pin_raw = ~{dbp_n, db_n, bsy_n, sel_n, atn_n, ack_n, io_n, rst_n};
    logic [NIN-1:0] pin;
    for (genvar i = 0; i < NIN; i++) begin : g_sync
        rc_sync u (.clk, .rst, .tick(1'b1), .pin(pin_raw[i]),
                   .level(), .now(pin[i]), .rise(), .fall());
    end
    wire [7:0] s_db  = pin[13:6];
    wire       s_bsy = pin[5];
    wire       s_sel = pin[4];
    wire       s_atn = pin[3];
    wire       s_ack = pin[2];
    wire       s_io  = pin[1];
    wire       s_rst = pin[0];
    // Parity is generated, not checked (doc: gap). REQ, C/D and MSG are
    // our own outputs.
    wire       unused_in = pin[14] ^ req_n ^ cd_n ^ msg_n;

    localparam logic [2:0] PH_DOUT = 3'd0, PH_DIN = 3'd1, PH_CMD = 3'd2,
                           PH_STAT = 3'd3, PH_MOUT = 3'd6, PH_MIN = 3'd7;

    typedef enum logic [3:0] {
        T_IDLE, T_SEL, T_SEL_WAIT, T_SEL_DLY, T_SETTLE, T_TXB, T_TX_ACK, T_TX_END,
        T_RX, T_RX_HOST, T_RX_END, T_NEXT, T_CMDV, T_RSP, T_DI_GET, T_FREE
    } st_t;
    typedef enum logic [2:0] {
        J_MOUT, J_MIN_REJ, J_CMD, J_DIN, J_DOUT, J_STAT, J_MIN_CC, J_HOST
    } job_t;
    typedef enum logic [1:0] { M_NEW, M_EXTLEN, M_EXTBODY, M_TWO } msg_t;

    st_t         st;
    job_t        job, after;      // after: where a message out exchange returns
    msg_t        mst;
    logic [5:0]  dly;
    logic [15:0] sdly;            // SEL_REQ_DLY ticks left
    logic [2:0]  o_ph;            // MSG, C/D, I/O we drive
    logic        o_bsy, o_req, o_den;
    logic [7:0]  o_db, rx_b, tx_b;
    logic        ident, abort, reject;
    logic [2:0]  lun;
    logic [3:0]  idx;
    logic [7:0]  ext_rem;
    logic [31:0] rem;
    logic [7:0]  status;
    logic [1:0]  dir;

    function automatic logic [4:0] group_len(input logic [2:0] g);
        case (g)
            3'd1, 3'd2, 3'd7: group_len = 5'd10;
            3'd5:             group_len = 5'd12;
            default:          group_len = 5'd6;    // 0, 6; 3 and 4 reserved
        endcase
    endfunction

    function automatic logic [2:0] low_bit(input logic [7:0] b);
        low_bit = 3'd0;
        for (int i = 7; i >= 0; i--)
            if (b[i]) low_bit = 3'(i);
    endfunction

    // selection: BSY false, SEL true, I/O false (not reselection), one of
    // our IDs on the bus and at most one other bit (the initiator)
    wire [7:0] mine = s_db & id_mask;
    wire [3:0] nbits = 4'(s_db[0]) + 4'(s_db[1]) + 4'(s_db[2]) + 4'(s_db[3]) +
                       4'(s_db[4]) + 4'(s_db[5]) + 4'(s_db[6]) + 4'(s_db[7]);
    wire       selected = !s_bsy && s_sel && !s_io && (mine != 8'h00) &&
                          (nbits <= 4'd2);

    // the phase a job runs in
    function automatic logic [2:0] job_ph(input job_t j);
        case (j)
            J_MOUT:              job_ph = PH_MOUT;
            J_MIN_REJ, J_MIN_CC: job_ph = PH_MIN;
            J_CMD:               job_ph = PH_CMD;
            J_DIN:               job_ph = PH_DIN;
            J_DOUT:              job_ph = PH_DOUT;
            default:             job_ph = PH_STAT;
        endcase
    endfunction

    // start a job's next byte: phase lines first, then bus settle. The
    // pseudo-job J_HOST (after a message exchange that followed the CDB)
    // goes back to handing the command over.
    task automatic go_job(input job_t j);
        if (j == J_HOST) begin
            cmd_valid <= 1'b1;
            st <= T_CMDV;
        end else begin
            job <= j;
            o_ph <= job_ph(j);
            o_den <= 1'b0;
            dly <= 6'(SETTLE);
            st <= T_SETTLE;
        end
    endtask

    // the next byte of the phase the target is already in: the phase lines
    // are set and have settled, so no bus settle (that is for a change of
    // phase), only the data setup before REQ that T_TXB counts
    task automatic next_byte(input job_t j);
        job <= j;
        o_den <= 1'b0;
        if (j == J_DIN)
            st <= T_DI_GET;
        else begin
            o_req <= 1'b1;
            st <= T_RX;
        end
    endtask

    assign db_pull   = o_den ? o_db : 8'h00;
    assign dbp_pull  = o_den && ~^o_db;
    assign bsy_pull  = o_bsy;
    assign sel_pull  = 1'b0;
    assign atn_pull  = 1'b0;
    assign ack_pull  = 1'b0;
    assign rst_pull  = 1'b0;
    assign req_pull  = o_req;
    assign msg_pull  = o_bsy && o_ph[2];
    assign cd_pull   = o_bsy && o_ph[1];
    assign io_pull   = o_bsy && o_ph[0];
    assign busy      = o_bsy;
    assign cmd_len   = group_len(cmd_cdb[127:125]);
    assign cmd_lun   = ident ? lun : cmd_cdb[119:117];
    assign rsp_ready = (st == T_RSP);
    assign di_ready  = (st == T_DI_GET);
    assign do_byte   = rx_b;

    always_ff @(posedge clk) begin
        bus_reset <= 1'b0;
        if (rst || s_rst) begin
            st <= T_IDLE;
            job <= J_CMD; after <= J_CMD; mst <= M_NEW;
            dly <= 6'd0; sdly <= 16'd0; o_ph <= 3'd0;
            o_bsy <= 1'b0; o_req <= 1'b0; o_den <= 1'b0;
            o_db <= 8'h00; rx_b <= 8'h00; tx_b <= 8'h00;
            ident <= 1'b0; abort <= 1'b0; reject <= 1'b0; lun <= 3'd0;
            idx <= 4'd0; ext_rem <= 8'd0; rem <= 32'd0; status <= 8'h00;
            dir <= 2'd0;
            cmd_valid <= 1'b0; do_valid <= 1'b0;
            if (!rst && st != T_IDLE)
                bus_reset <= 1'b1;
            if (rst) begin
                cmd_id <= 3'd0; cmd_cdb <= 128'd0;
            end
        end else begin
            unique case (st)
            T_IDLE: if (selected) begin
                dly <= 6'(DESKEW);
                st <= T_SEL;
            end
            T_SEL:
                if (!selected)
                    st <= T_IDLE;
                else if (tick) begin
                    if (dly != 6'd0)
                        dly <= dly - 6'd1;
                    else begin
                        o_bsy <= 1'b1;
                        cmd_id <= low_bit(mine);
                        ident <= 1'b0; abort <= 1'b0; reject <= 1'b0;
                        mst <= M_NEW; idx <= 4'd0;
                        cmd_cdb <= 128'd0;
                        st <= T_SEL_WAIT;
                    end
                end
            T_SEL_WAIT: if (!s_sel) begin
                if (SEL_REQ_DLY != 0) begin
                    sdly <= 16'(SEL_REQ_DLY);
                    st <= T_SEL_DLY;
                end else if (s_atn) begin
                    // ATN with the selection: the initiator has messages
                    after <= J_CMD;
                    go_job(J_MOUT);
                end else
                    go_job(J_CMD);
            end
            T_SEL_DLY: if (tick) begin
                if (sdly > 16'd1)
                    sdly <= sdly - 16'd1;
                else if (s_atn) begin
                    after <= J_CMD;
                    go_job(J_MOUT);
                end else
                    go_job(J_CMD);
            end

            // phase lines set; wait bus settle, then the byte
            T_SETTLE: if (tick) begin
                if (dly != 6'd0)
                    dly <= dly - 6'd1;
                else if (job == J_DIN)
                    st <= T_DI_GET;
                else if (o_ph[0]) begin
                    // in to the initiator: the byte to send
                    o_db <= tx_b;
                    o_den <= 1'b1;
                    dly <= 6'(DESKEW);
                    st <= T_TXB;
                end else begin
                    o_req <= 1'b1;
                    st <= T_RX;
                end
            end
            T_DI_GET: if (di_valid) begin
                o_db <= di_byte;
                o_den <= 1'b1;
                dly <= 6'(DESKEW);
                st <= T_TXB;
            end
            T_TXB: if (tick) begin
                if (dly != 6'd0)
                    dly <= dly - 6'd1;
                else begin
                    o_req <= 1'b1;
                    st <= T_TX_ACK;
                end
            end
            T_TX_ACK: if (s_ack) begin
                o_req <= 1'b0;
                st <= T_TX_END;
            end
            T_TX_END: if (!s_ack)
                st <= T_NEXT;

            T_RX: if (s_ack) begin
                rx_b <= s_db;
                if (job == J_DOUT) begin
                    do_valid <= 1'b1;
                    st <= T_RX_HOST;
                end else begin
                    o_req <= 1'b0;
                    st <= T_RX_END;
                end
            end
            T_RX_HOST: if (do_ready) begin
                do_valid <= 1'b0;
                o_req <= 1'b0;
                st <= T_RX_END;
            end
            T_RX_END: if (!s_ack)
                st <= T_NEXT;

            // a byte is done: what next
            T_NEXT: begin
                unique case (job)
                J_MOUT: begin
                    logic ab, rj;
                    ab = abort; rj = reject;
                    unique case (mst)
                    M_NEW:
                        if (rx_b[7]) begin
                            ident <= 1'b1;
                            lun <= rx_b[2:0];
                        end else if (rx_b == 8'h01)
                            mst <= M_EXTLEN;
                        else if (rx_b == 8'h06 || rx_b == 8'h0C)
                            ab = 1'b1;           // ABORT, BUS DEVICE RESET
                        else if (rx_b[7:4] == 4'h2) begin
                            mst <= M_TWO;
                            rj = 1'b1;
                        end else if (rx_b != 8'h08 && rx_b != 8'h07)
                            rj = 1'b1;           // not NOP, not REJECT
                    M_EXTLEN: begin
                        ext_rem <= rx_b;
                        mst <= (rx_b == 8'd1) ? M_TWO : M_EXTBODY;
                        rj = 1'b1;
                    end
                    M_EXTBODY: begin
                        ext_rem <= ext_rem - 8'd1;
                        if (ext_rem == 8'd2)
                            mst <= M_TWO;
                    end
                    M_TWO: mst <= M_NEW;
                    default: mst <= M_NEW;
                    endcase
                    abort <= ab;
                    reject <= rj;
                    if (s_atn)
                        go_job(J_MOUT);
                    else if (ab)
                        st <= T_FREE;
                    else if (rj) begin
                        reject <= 1'b0;
                        mst <= M_NEW;
                        tx_b <= 8'h07;           // MESSAGE REJECT
                        go_job(J_MIN_REJ);
                    end else
                        go_job(after);
                end
                J_MIN_REJ:
                    if (s_atn)
                        go_job(J_MOUT);
                    else
                        go_job(after);
                J_CMD: begin
                    cmd_cdb[127 - 8 * idx -: 8] <= rx_b;
                    idx <= idx + 4'd1;
                    if ((idx == 4'd0 ? group_len(rx_b[7:5]) : cmd_len) == 5'(idx) + 5'd1) begin
                        if (s_atn) begin
                            after <= J_HOST;
                            go_job(J_MOUT);
                        end else begin
                            cmd_valid <= 1'b1;
                            st <= T_CMDV;
                        end
                    end else
                        next_byte(J_CMD);
                end
                J_DIN, J_DOUT:
                    if (rem == 32'd1) begin
                        tx_b <= status;
                        go_job(J_STAT);
                    end else begin
                        rem <= rem - 32'd1;
                        next_byte(job);
                    end
                J_STAT: begin
                    tx_b <= 8'h00;               // COMMAND COMPLETE
                    go_job(J_MIN_CC);
                end
                default:                          // J_MIN_CC
                    st <= T_FREE;
                endcase
            end

            T_CMDV: if (cmd_ack) begin
                cmd_valid <= 1'b0;
                st <= T_RSP;
            end
            T_RSP: if (rsp_valid) begin
                status <= rsp_status;
                dir <= rsp_dir;
                rem <= rsp_len;
                if (rsp_len != 32'd0 && rsp_dir == 2'd1)
                    go_job(J_DIN);
                else if (rsp_len != 32'd0 && rsp_dir == 2'd2)
                    go_job(J_DOUT);
                else begin
                    tx_b <= rsp_status;
                    go_job(J_STAT);
                end
            end

            T_FREE: begin
                o_bsy <= 1'b0;
                o_req <= 1'b0;
                o_den <= 1'b0;
                o_ph <= 3'd0;
                st <= T_IDLE;
            end
            default: st <= T_IDLE;
            endcase
        end
    end

    wire unused = unused_in ^ (^dir);

endmodule

`default_nettype wire
