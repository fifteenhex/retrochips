// scn2681_ct.sv - the SCN2681's 16-bit counter/timer.
//
// Source: the SCN2681 data sheet, Signetics 1986 Microprocessor data
// manual, pp. 2-193, 2-200 (OPCR[3:2], ACR[6:4]) and 2-201 (Table 4, ISR[3],
// CTUR/CTLR). Where it is silent the MC68HC681 user's manual (Motorola's
// derivative, section 3.5) was read as a cross-check; doc/scn2681.md lists
// what that settled and what neither says.
//
// TIMER MODE (ACR[6] = 1): a programmable divider that runs continuously.
// The output is a square wave whose period is twice the preload value in
// source clocks: each source clock counts down, and the count that leaves
// 0001 ("terminal count") inverts the output and reloads the preload. A
// change to CTUR/CTLR therefore takes effect at the next half period. The
// counter-ready bit (ISR[3]) is set once per square-wave cycle, as the
// output rises; the stop command clears it and does not stop the timer;
// the start command ends the current cycle, sets the output high and
// reloads.
//
// COUNTER MODE (ACR[6] = 0): the start command loads the preload and
// starts counting down; the count from 0001 to 0000 sets ISR[3] and takes
// the output low; it keeps counting past 0000 (through FFFF). The stop
// command stops it, clears ISR[3] and takes the output high. CTU/CTL read
// the count.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module scn2681_ct (
    input  var logic        clk,
    input  var logic        rst,
    input  var logic        x1_en,
    input  var logic [2:0]  mode,      // ACR[6:4]
    input  var logic [15:0] preload,   // {CTUR, CTLR}
    input  var logic        ip2_en,    // rising edge of IP2
    input  var logic        txa_en,    // channel A transmitter 1X clock
    input  var logic        txb_en,    // channel B transmitter 1X clock
    input  var logic        start,     // read of address E
    input  var logic        stop,      // read of address F
    output var logic [15:0] count,
    output var logic        out,       // the C/T output (OP3 and the clock selectors)
    output var logic        rdy        // ISR[3]
);
    logic [3:0] x1_pre, ip2_pre;

    always_ff @(posedge clk) begin
        if (rst) begin
            x1_pre  <= 4'd0;
            ip2_pre <= 4'd0;
        end else begin
            if (x1_en)  x1_pre  <= x1_pre + 4'd1;
            if (ip2_en) ip2_pre <= ip2_pre + 4'd1;
        end
    end

    wire x1_16  = x1_en && x1_pre == 4'd15;
    wire ip2_16 = ip2_en && ip2_pre == 4'd15;

    // Table 4, p. 2-201
    logic src;
    always_comb
        unique case (mode)
            3'b000: src = ip2_en;      // counter, IP2
            3'b001: src = txa_en;      // counter, TxCA 1X
            3'b010: src = txb_en;      // counter, TxCB 1X
            3'b011: src = x1_16;       // counter, X1/16
            3'b100: src = ip2_en;      // timer, IP2
            3'b101: src = ip2_16;      // timer, IP2/16
            3'b110: src = x1_en;       // timer, X1
            default: src = x1_16;      // timer, X1/16
        endcase

    wire timer = mode[2];
    logic run;
    wire  tc = count == 16'd1;

    always_ff @(posedge clk) begin
        if (rst) begin
            count <= 16'd0;
            out   <= 1'b1;
            rdy   <= 1'b0;
            run   <= 1'b0;
        end else if (start) begin
            count <= preload;
            out   <= 1'b1;
            run   <= 1'b1;
        end else begin
            if (stop) begin
                rdy <= 1'b0;
                run <= 1'b0;
                if (!timer)
                    out <= 1'b1;
            end
            if (src && timer) begin
                if (tc) begin
                    count <= preload;
                    out   <= !out;
                    if (!out)
                        rdy <= 1'b1;
                end else begin
                    count <= count - 16'd1;
                end
            end else if (src && run && !stop) begin
                count <= count - 16'd1;
                if (tc) begin
                    rdy <= 1'b1;
                    out <= 1'b0;
                end
            end
        end
    end
endmodule

`default_nettype wire
