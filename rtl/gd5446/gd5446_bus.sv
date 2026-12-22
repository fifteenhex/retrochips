// gd5446_bus.sv - the CL-GD5446's PCI target cycle, in front of the core.
//
// Source: CL-GD5446 TRM 2.4 (PCI bus interface), chapter 7 (the BARs
// and the command register), the Preliminary Data Book's pin tables
// (Table 1-1, Host Interface). PCI Local Bus Specification 2.1 for the
// cycle itself, which the TRM assumes.
//
// A TARGET, NEVER A MASTER (p.9-24: "The CL-GD5446 is never a bus
// master"). The address phase is the clock FRAME# is first low: C/BE#
// carries the command and AD the address. Decoding:
//
//   0010/0011  I/O read/write:  3B0h-3DFh when PCI04[0]
//   0110/0111  memory:          BAR0 (32 Mbytes), BAR1 (4 Kbytes) and
//                               A0000h-BFFFFh, when PCI04[1]
//   1010/1011  configuration:   type 0 (AD[1:0] = 00) with IDSEL
//
// DEVSEL# is driven two clocks after the address phase ("medium", PCI04
// bits 26:25 = 01, p.7-4). One data phase per cycle: the core's request
// runs while IRDY# is awaited, TRDY# answers for one clock, and a master
// that keeps FRAME# low for more is told to stop (STOP# with TRDY#, a
// disconnect). PAR is driven with the read data, even parity over AD and
// C/BE# (PCI 2.1 3.7.1); parity is not checked on writes.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module gd5446_bus (
    input  var logic        clk,         // PCI CLK
    input  var logic        rst_n,       // RST#
    input  var logic        frame_n,
    input  var logic        irdy_n,
    input  var logic        idsel,
    input  var logic [31:0] ad_in,
    input  var logic [3:0]  cbe_n,
    output var logic [31:0] ad_out,
    output var logic        ad_oe,
    output var logic        par_out,
    output var logic        par_oe,
    output var logic        trdy_n,
    output var logic        trdy_oe,
    output var logic        stop_n,
    output var logic        stop_oe,
    output var logic        devsel_n,
    output var logic        devsel_oe,

    // the configuration the core holds
    input  var logic [6:0]  bar0,        // PCI10[31:25]
    input  var logic [19:0] bar1,        // PCI14[31:12]
    input  var logic        mem_en,      // PCI04[1]
    input  var logic        io_en,       // PCI04[0]

    // the core's host port
    output var logic        h_req,
    output var logic [2:0]  h_space,
    output var logic [24:0] h_addr,
    output var logic        h_we,
    output var logic [3:0]  h_be,
    output var logic [31:0] h_wdata,
    input  var logic        h_ack,
    input  var logic [31:0] h_rdata
);

    typedef enum logic [2:0] { B_IDLE, B_DECODE, B_WAIT_IRDY, B_RUN, B_TRDY, B_DONE } bstate_t;
    bstate_t st;

    logic [31:0] addr_q;
    logic [3:0]  cmd_q;
    logic        hit, we_q;
    logic [2:0]  space_q;
    logic [24:0] haddr_q;
    logic [31:0] rdata_q;

    // the decode, from the latched address and command
    always_comb begin
        hit     = 1'b0;
        space_q = 3'd0;
        haddr_q = 25'd0;
        we_q    = cmd_q[0];
        case (cmd_q[3:1])
            3'b001: begin                                           // I/O
                if (io_en && addr_q[31:10] == 22'd0 && addr_q[9:4] >= 6'h3B && addr_q[9:4] <= 6'h3D) begin
                    hit = 1'b1; space_q = 3'd0; haddr_q = {15'd0, addr_q[9:0]};
                end
            end
            3'b011: begin                                           // memory
                if (mem_en && addr_q[31:25] == bar0) begin
                    hit = 1'b1; space_q = 3'd1; haddr_q = addr_q[24:0];
                end else if (mem_en && addr_q[31:12] == bar1) begin
                    hit = 1'b1; space_q = 3'd2; haddr_q = {13'd0, addr_q[11:0]};
                end else if (mem_en && addr_q[31:17] == 15'b0000_0000_0000_101) begin
                    hit = 1'b1; space_q = 3'd4; haddr_q = {8'd0, addr_q[16:0]};
                end
            end
            3'b101: begin                                           // configuration, type 0
                if (idsel_q && addr_q[1:0] == 2'b00) begin
                    hit = 1'b1; space_q = 3'd3; haddr_q = {17'd0, addr_q[7:0]};
                end
            end
            default: ;
        endcase
    end

    logic idsel_q;

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            st <= B_IDLE;
            h_req <= 1'b0;
            ad_oe <= 1'b0; par_oe <= 1'b0;
            trdy_n <= 1'b1; trdy_oe <= 1'b0;
            stop_n <= 1'b1; stop_oe <= 1'b0;
            devsel_n <= 1'b1; devsel_oe <= 1'b0;
            addr_q <= 32'd0; cmd_q <= 4'd0; idsel_q <= 1'b0;
            h_space <= 3'd0; h_addr <= 25'd0; h_we <= 1'b0; h_be <= 4'd0; h_wdata <= 32'd0;
            rdata_q <= 32'd0;
        end else begin
            case (st)
            B_IDLE: begin
                ad_oe <= 1'b0; par_oe <= 1'b0;
                trdy_oe <= 1'b0; stop_oe <= 1'b0; devsel_oe <= 1'b0;
                trdy_n <= 1'b1; stop_n <= 1'b1; devsel_n <= 1'b1;
                if (!frame_n) begin                                  // the address phase
                    addr_q  <= ad_in;
                    cmd_q   <= cbe_n;
                    idsel_q <= idsel;
                    st      <= B_DECODE;
                end
            end
            B_DECODE: begin
                // one clock after the address: claim with DEVSEL# (medium)
                if (hit) begin
                    devsel_n  <= 1'b0;
                    devsel_oe <= 1'b1;
                    trdy_oe   <= 1'b1;
                    stop_oe   <= 1'b1;
                    h_space   <= space_q;
                    h_addr    <= haddr_q;
                    h_we      <= we_q;
                    st        <= B_WAIT_IRDY;
                end else begin
                    st <= B_IDLE;                                    // not ours
                end
            end
            B_WAIT_IRDY: begin
                // byte enables and write data are valid with IRDY#
                if (!irdy_n) begin
                    h_be    <= ~cbe_n;
                    h_wdata <= ad_in;
                    h_req   <= 1'b1;
                    st      <= B_RUN;
                end
            end
            B_RUN: begin
                if (h_ack) begin
                    h_req   <= 1'b0;
                    rdata_q <= h_rdata;
                    if (!h_we) begin
                        ad_out <= h_rdata;
                        ad_oe  <= 1'b1;
                    end
                    trdy_n <= 1'b0;
                    // more than one data phase asked for: disconnect
                    stop_n <= frame_n;
                    st     <= B_TRDY;
                end
            end
            B_TRDY: begin
                // the data transfers on this clock (IRDY# is still low)
                trdy_n <= 1'b1;
                stop_n <= 1'b1;
                devsel_n <= 1'b1;
                ad_oe  <= 1'b0;
                par_oe <= !h_we;                                     // PAR follows the data by a clock
                st     <= B_DONE;
            end
            B_DONE: begin
                par_oe    <= 1'b0;
                trdy_oe   <= 1'b0;
                stop_oe   <= 1'b0;
                devsel_oe <= 1'b0;
                st        <= B_IDLE;
            end
            default: st <= B_IDLE;
            endcase
        end
    end

    // even parity over AD and C/BE# of the data phase just driven
    assign par_out = ^{rdata_q, cbe_n};

endmodule
