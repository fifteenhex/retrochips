// z85c30.sv - Zilog Z85C30 serial communications controller (SCC),
// asynchronous modes. Functional core.
//
// Two channels (z85c30_chan.sv), the bus interface with its register
// pointer, the two registers the channels share (WR2, the vector, and
// WR9, master interrupt control and resets) and the interrupt logic: six
// sources in a fixed daisy chain (A Rx, A Tx, A Ext/Status, B Rx, B Tx,
// B Ext/Status, highest first), each with an IP bit (from the channel)
// and an IUS bit (here).
//
// The bus. `ab` and `dc` are the chip's A//B and D//C pins: 1 = channel
// A, 1 = data. A data access reads the receive FIFO or writes the
// transmit buffer of the selected channel. A control access goes to the
// register the pointer selects, and the pointer then returns to zero:
// the pointer is written by WR0 (D2..D0, plus 8 with the Point High
// command), and there is one pointer for both channels. Accesses happen
// on the clk on which `cs` is high; `dout` is combinational.
//
// Interrupt acknowledge. A read with `intack_n` low is an acknowledge:
// `ab`, `dc` and the pointer are ignored, the highest requesting source
// gets its IUS bit, and the vector is driven unless WR9 NV is set. The
// Macintosh never runs one, so on a Mac no IUS bit is ever set, Reset
// Highest IUS does nothing, IEO follows IEI, and /INT is simply the OR
// of the enabled IP bits under MIE (doc/z85c30.md). WR9 D5 (software
// acknowledge, Z85C30 only) makes a read of RR2 the acknowledge instead.
//
// Index convention for per-channel vectors: [1] is channel A and [0] is
// channel B, the value of the A//B pin that selects it.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module z85c30 #(
    parameter int SYNC_CELL = 1    // RTxC cycles per synchronous bit cell (z85c30_chan)
) (
    input  var logic            clk,
    input  var logic            rst,       // synchronous, active high: hardware reset
    input  var logic            pclk_en,   // one clk per PCLK cycle
    input  var logic [1:0]      rtxc_en,   // one clk per RTxC cycle, per channel

    // processor bus
    input  var logic            cs,        // one-clk strobe: /CE with /RD or /WR
    input  var logic            rw,        // 1 = read
    input  var logic            ab,        // A//B: 1 = channel A
    input  var logic            dc,        // D//C: 1 = data
    input  var logic [7:0]      din,
    output var logic [7:0]      dout,
    output var logic            dout_oe,

    // interrupts
    input  var logic            intack_n,  // /INTACK
    input  var logic            iei,       // IEI, high = no higher device active
    output var logic            ieo,
    output var logic            int_pull,  // 1 = pulling /INT low

    // serial pins, [1] = channel A, [0] = channel B
    input  var logic [1:0]      rxd,
    output var logic [1:0]      txd,
    output var logic [1:0]      rts_n,
    input  var logic [1:0]      cts_n,
    output var logic [1:0]      dtr_req_n,
    input  var logic [1:0]      dcd_n,
    input  var logic [1:0]      trxc_in,
    output var logic [1:0]      trxc_out,
    output var logic [1:0]      trxc_oe,
    input  var logic [1:0]      sync_n_in,
    output var logic [1:0]      sync_n_out,
    output var logic [1:0]      sync_n_oe,
    output var logic [1:0]      wreq_n_out,
    output var logic [1:0]      wreq_oe,

    // byte-level host side, per channel
    output var logic [1:0]      tx_char_valid,  // one clk: a character left TxD
    output var logic [1:0][7:0] tx_char,
    input  var logic [1:0]      rx_char_valid,  // offer a whole character...
    input  var logic [1:0][7:0] rx_char,
    output var logic [1:0]      rx_char_ready   // ...taken on a clk with both high
);

    // ---- shared registers and the pointer ----------------------------------

    logic [3:0] ptr;
    logic [7:0] wr2;
    logic [5:0] wr9;    // D5 soft INTACK, D4 status high, D3 MIE, D2 DLC, D1 NV, D0 VIS

    wire acc    = cs && intack_n;
    wire ctl_wr = acc && !rw && !dc;
    wire ctl_rd = acc &&  rw && !dc;
    wire [3:0] reg_sel = dc ? 4'd8 : ptr;

    wire w9     = ctl_wr && ptr == 4'd9;
    wire hw_cmd = w9 && din[7:6] == 2'b11;
    wire hrst   = rst || hw_cmd;
    wire [1:0] crst = {hrst || (w9 && din[7:6] == 2'b10),
                       hrst || (w9 && din[7:6] == 2'b01)};

    wire mie  = wr9[3];
    wire w0   = ctl_wr && ptr == 4'd0;
    wire c_rhius = w0 && din[5:3] == 3'd7;   // reset highest IUS

    always_ff @(posedge clk) begin
        if (rst) begin
            ptr <= '0; wr2 <= '0; wr9 <= '0;
        end else begin
            if (cs && !dc) begin
                // any control access leaves the pointer at zero, except a
                // WR0 write, which sets it (Point High adds eight)
                if (w0) ptr <= {din[5:3] == 3'd1, din[2:0]};
                else    ptr <= '0;
            end
            if (ctl_wr && ptr == 4'd2) wr2 <= din;
            // a hardware reset by command takes the other bits as written
            if (w9) wr9 <= din[5:0];
        end
    end

    // ---- channels ----------------------------------------------------------

    logic [1:0][7:0] rr0, rr1, rr10, rr12, rr13, rr15, rxdat;
    logic [1:0]      ip_rx, ip_tx, ip_ext, rx_spec;

    for (genvar c = 0; c < 2; c++) begin : g_ch
        z85c30_chan #(.SYNC_CELL(SYNC_CELL)) u (
            .clk, .por(rst), .hrst, .crst(crst[c]), .pclk_en,
            .rtxc_ev(rtxc_en[c]),
            .wr(acc && !rw && ab == 1'(c)), .wreg(reg_sel), .din,
            .rd_pop(acc && rw && ab == 1'(c) && reg_sel == 4'd8),
            .rxd(rxd[c]), .txd(txd[c]), .rts_n(rts_n[c]), .cts_n(cts_n[c]),
            .dtr_req_n(dtr_req_n[c]), .dcd_n(dcd_n[c]),
            .trxc_in(trxc_in[c]), .trxc_out(trxc_out[c]), .trxc_oe(trxc_oe[c]),
            .sync_n_in(sync_n_in[c]), .sync_n_out(sync_n_out[c]),
            .sync_n_oe(sync_n_oe[c]),
            .wreq_n_out(wreq_n_out[c]), .wreq_oe(wreq_oe[c]),
            .tx_char_valid(tx_char_valid[c]), .tx_char(tx_char[c]),
            .rx_char_valid(rx_char_valid[c]), .rx_char(rx_char[c]),
            .rx_char_ready(rx_char_ready[c]),
            .rr0(rr0[c]), .rr1(rr1[c]), .rr10(rr10[c]), .rr12(rr12[c]),
            .rr13(rr13[c]), .rr15(rr15[c]), .rx_data(rxdat[c]),
            .ip_rx(ip_rx[c]), .ip_tx(ip_tx[c]), .ip_ext(ip_ext[c]),
            .rx_special(rx_spec[c])
        );
    end

    // ---- interrupt daisy chain ---------------------------------------------
    //
    // Source i, highest priority first: 0 A Rx, 1 A Tx, 2 A Ext,
    // 3 B Rx, 4 B Tx, 5 B Ext.

    wire [5:0] ip = {ip_ext[0], ip_tx[0], ip_rx[0], ip_ext[1], ip_tx[1], ip_rx[1]};
    logic [5:0] ius;

    // a source requests while no IUS at its own or a higher priority is set
    logic [5:0] req;
    always_comb begin
        for (int i = 0; i < 6; i++)
            req[i] = ip[i] && !(|(ius & ((6'd2 << i) - 6'd1)));
    end

    // lowest set index, one-hot
    function automatic logic [5:0] first1(input logic [5:0] v);
        first1 = v & (~v + 6'd1);
    endfunction

    wire [5:0] req_hi = first1(req);
    wire [5:0] ius_hi = first1(ius);
    wire [5:0] ip_hi  = first1(ip);

    // status code V3..V1 (Table 7-4) of a one-hot source; none is 011
    function automatic logic [2:0] code(input logic [5:0] s);
        unique case (s)
            6'b000001: code = rx_spec[1] ? 3'b111 : 3'b110;
            6'b000010: code = 3'b100;
            6'b000100: code = 3'b101;
            6'b001000: code = rx_spec[0] ? 3'b011 : 3'b010;
            6'b010000: code = 3'b000;
            6'b100000: code = 3'b001;
            default:   code = 3'b011;
        endcase
    endfunction

    // status low replaces V3..V1; status high puts the same code in
    // V4..V6 with the bit order reversed (V4 = V3, V6 = V1)
    function automatic logic [7:0] modvec(input logic [2:0] k);
        modvec = wr9[4] ? {wr2[7], k[0], k[1], k[2], wr2[3:0]}
                      : {wr2[7:4], k, wr2[0]};
    endfunction

    // RR2 in channel B: the source under service, else the highest
    // pending one; always with status, whatever VIS says.
    wire [7:0] rr2b = modvec(code(|ius ? ius_hi : ip_hi));

    wire any_req = mie && iei && |req;
    wire hw_ack  = cs && rw && !intack_n;
    wire sw_ack  = ctl_rd && ptr == 4'd2 && wr9[5];
    wire [7:0] ack_vec = wr9[0] ? modvec(code(req_hi)) : wr2;

    logic [5:0] ius_n;
    always_comb begin
        ius_n = ius;
        if (c_rhius) ius_n = ius_n & ~ius_hi;
        if ((hw_ack || sw_ack) && any_req) ius_n = ius_n | req_hi;
        if (crst[1]) ius_n = ius_n & 6'b111000;
        if (crst[0]) ius_n = ius_n & 6'b000111;
    end

    always_ff @(posedge clk) begin
        if (hrst) ius <= '0;
        else      ius <= ius_n;
    end

    assign int_pull = any_req;
    assign ieo = iei && !wr9[2] && !(|ius) && !(!intack_n && mie && |ip);

    // ---- read data -----------------------------------------------------------

    always_comb begin
        dout    = 8'h00;
        dout_oe = 1'b0;
        if (cs && rw && !intack_n) begin
            dout    = ack_vec;
            dout_oe = any_req && !wr9[1];
        end else if (cs && rw) begin
            dout_oe = 1'b1;
            unique case (reg_sel)
                4'd0, 4'd4:   dout = rr0[ab];
                4'd1, 4'd5:   dout = rr1[ab];
                4'd2, 4'd6:   dout = ab ? wr2 : rr2b;
                4'd3, 4'd7:   dout = ab ? {2'b00, ip[0], ip[1], ip[2],
                                                  ip[3], ip[4], ip[5]} : 8'h00;
                4'd8:         dout = rxdat[ab];
                4'd9, 4'd13:  dout = rr13[ab];
                4'd10, 4'd14: dout = rr10[ab];
                4'd11, 4'd15: dout = rr15[ab];
                4'd12:        dout = rr12[ab];
            endcase
        end
    end

endmodule

`default_nettype wire
