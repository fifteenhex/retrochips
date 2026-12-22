// i82596_bus.sv - the 82596CA's own bus cycle around the core: HOLD and
// HLDA, ADS, W/R, BE3-0, A31-2, RDY and BRDY, BLAST, BOFF, AHOLD, LOCK,
// data parity and PCHK, and the PORT and RESET pins.
//
// Source: 82596CA data sheet (Intel 1996 Networking databook, pp. 1-66
// to 1-69 pin descriptions, 1-125 and after the bus figures); the
// 82596DX's (290219-006 pp. 10-13) says the same for the pins they
// share. doc/i82596.md lists what is modelled without a document.
//
// The core's memory port becomes i486-style single transfers:
//
//   HOLD up; wait for HLDA. T1: ADS low, the address, BE3-0, W/R, and
//   LOCK low for a locked access. T2 (repeated as wait states): ADS
//   high, BLAST low -- every transfer is the last of its "burst" -- and
//   for a write the data and its even parity on D31-0 and DP3-0, until
//   RDY or BRDY is low at a CLK rising edge. A read takes D31-0 there,
//   and PCHK goes low for the next clock if an enabled byte's parity is
//   odd. BOFF low abandons the transfer and floats the bus until BOFF
//   goes high, when the transfer starts again with ADS (p. 1-67). AHOLD
//   floats A31-2 at once and holds off the next T1.
//
// HOLD drops when the core has nothing more to ask, unless a locked
// sequence (a statistical counter's read and write, 290219-006 p. 34) is
// in progress; LOCK stays low from its first T1 to the end of its last
// transfer. HLDA going low while the bus is held releases it after the
// transfer in progress.
//
// All pins are levels, active-low ones as on the package (`_n`). CLK
// is a pin too: its rising edge is the core's clock enable, so the core
// clock must be at least four times CLK. Inputs pass through rc_sync and
// are looked at on the CLK edge.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module i82596_bus
#(
    parameter logic [15:0] SEED = 16'hACE1
) (
    input  var logic        clk,          // core clock, not a package pin
    input  var logic        CLK,
    input  var logic        RESET,
    input  var logic        LE_BE_n,      // LE/BE: high = little endian
    input  var logic        PORT_n,
    input  var logic        CA,
    output var logic        INT,          // INT/INT, polarity from SYSBUS

    // the bus
    input  var logic [31:0] d_in,
    output var logic [31:0] d_out,
    output var logic        d_oe,
    input  var logic [3:0]  dp_in,
    output var logic [3:0]  dp_out,
    output var logic        PCHK_n,
    output var logic [31:2] a,
    output var logic        a_oe,
    output var logic [3:0]  be_n,
    output var logic        w_r,          // 1 = write
    output var logic        ads_n,
    output var logic        blast_n,
    output var logic        lock_n,
    output var logic        ctl_oe,       // ADS, W/R, BE3-0, BLAST, LOCK driven
    input  var logic        RDY_n,
    input  var logic        BRDY_n,
    input  var logic        BOFF_n,
    input  var logic        AHOLD,
    input  var logic        BS16_n,
    output var logic        HOLD,
    input  var logic        HLDA,
    input  var logic        BREQ,

    // the serial side, straight through to the core
    input  var logic        TxC,
    input  var logic        RxC,
    input  var logic        RxD,
    input  var logic        CRS_n,
    input  var logic        CDT_n,
    input  var logic        CTS_n,
    output var logic        TxD,
    output var logic        RTS_n,
    output var logic        LPBK_n
);
    // ---- pins in ----------------------------------------------------------
    logic clk_en, s_rst, s_port, s_rdy, s_brdy, s_boff, s_ahold, s_hlda, port_fall;
    rc_sync u_clk  (.clk, .rst(1'b0), .tick(1'b1), .pin(CLK), .level(), .now(),
                    .rise(clk_en), .fall());
    rc_sync u_rst  (.clk, .rst(1'b0), .tick(clk_en), .pin(RESET), .level(s_rst), .now(),
                    .rise(), .fall());
    rc_sync u_port (.clk, .rst(1'b0), .tick(clk_en), .pin(!PORT_n), .level(s_port), .now(),
                    .rise(port_fall), .fall());
    rc_sync u_rdy  (.clk, .rst(1'b0), .tick(1'b1), .pin(!RDY_n), .level(), .now(s_rdy),
                    .rise(), .fall());
    rc_sync u_brdy (.clk, .rst(1'b0), .tick(1'b1), .pin(!BRDY_n), .level(), .now(s_brdy),
                    .rise(), .fall());
    rc_sync u_boff (.clk, .rst(1'b0), .tick(1'b1), .pin(!BOFF_n), .level(), .now(s_boff),
                    .rise(), .fall());
    rc_sync u_ahld (.clk, .rst(1'b0), .tick(1'b1), .pin(AHOLD), .level(), .now(s_ahold),
                    .rise(), .fall());
    rc_sync u_hlda (.clk, .rst(1'b0), .tick(1'b1), .pin(HLDA), .level(), .now(s_hlda),
                    .rise(), .fall());
    // the data bus and parity, delayed as the strobes are
    logic [35:0] dq1, dq2;
    always_ff @(posedge clk) begin
        dq1 <= {dp_in, d_in};
        dq2 <= dq1;
    end
    wire [31:0] d_s  = dq2[31:0];
    wire [3:0]  dp_s = dq2[35:32];

    // ---- the core ----------------------------------------------------------
    logic        mem_req, mem_we, mem_lock, mem_ack;
    logic [31:0] mem_addr, mem_wdata, mem_rdata;
    logic [3:0]  mem_be;
    logic        irq_unused;
    logic [2:0]  cus_unused;
    logic [3:0]  rus_unused;
    logic [7:0]  sysbus_unused;

    i82596 #(.SEED(SEED)) u_core (
        .clk, .rst(s_rst), .clk_en, .le(LE_BE_n),
        .port_wr(port_fall), .port_d(d_s), .ca(CA),
        .int_pin(INT), .irq(irq_unused),
        .mem_req, .mem_we, .mem_lock, .mem_addr, .mem_be, .mem_wdata,
        .mem_rdata, .mem_ack, .mem_err(1'b0),
        .txc(TxC), .rxc(RxC), .rxd(RxD), .crs_n(CRS_n), .cdt_n(CDT_n), .cts_n(CTS_n),
        .txd(TxD), .rts_n(RTS_n), .lpbk_n(LPBK_n),
        .cus(cus_unused), .rus(rus_unused), .sysbus(sysbus_unused));

    // ---- the cycle -----------------------------------------------------------
    typedef enum logic [2:0] { B_IDLE, B_HOLD, B_T1, B_T2, B_BOFF, B_DONE } st_t;
    st_t  s;
    logic own;           // the bus is ours (HLDA seen)
    logic locked;        // LOCK is low

    // even parity: DP makes the count of ones in a byte and its DP even
    function automatic logic [3:0] par(input logic [31:0] d);
        par = {^d[31:24], ^d[23:16], ^d[15:8], ^d[7:0]};
    endfunction

    always_ff @(posedge clk) begin
        mem_ack <= 1'b0;
        if (s_rst) begin
            s <= B_IDLE; HOLD <= 1'b0; own <= 1'b0; locked <= 1'b0;
            ads_n <= 1'b1; blast_n <= 1'b1; PCHK_n <= 1'b1;
            d_oe <= 1'b0;
        end else if (clk_en) begin
            PCHK_n <= 1'b1;
            case (s)
            B_IDLE: begin
                ads_n <= 1'b1; blast_n <= 1'b1; d_oe <= 1'b0;
                if (mem_req && !mem_ack) begin
                    HOLD <= 1'b1;
                    s <= B_HOLD;
                end else if (!mem_lock) begin
                    HOLD <= 1'b0; own <= 1'b0; locked <= 1'b0;
                end
            end
            B_HOLD: begin
                if (s_hlda && !s_ahold) begin
                    own <= 1'b1;
                    ads_n <= 1'b0;
                    if (mem_lock) locked <= 1'b1;
                    s <= B_T1;
                end
            end
            B_T1, B_T2: begin
                ads_n <= 1'b1;
                if (s_boff) begin
                    // BOFF: float now, start the transfer again afterwards
                    blast_n <= 1'b1; d_oe <= 1'b0;
                    s <= B_BOFF;
                end else if (s == B_T1) begin
                    blast_n <= 1'b0;
                    d_oe <= mem_we;
                    s <= B_T2;
                end else if (s_rdy || s_brdy) begin
                    blast_n <= 1'b1; d_oe <= 1'b0;
                    mem_rdata <= d_s;
                    // PCHK: for the clock after the data, low on odd parity
                    // in an enabled byte (p. 1-66)
                    if (!mem_we)
                        PCHK_n <= ((par(d_s) ^ dp_s) & ~be_n) == 4'd0;
                    mem_ack <= 1'b1;
                    s <= B_DONE;
                end
            end
            B_BOFF: begin
                if (!s_boff) begin
                    ads_n <= 1'b0;
                    s <= B_T1;
                end
            end
            B_DONE: begin
                // the core takes the acknowledge on this edge; the next
                // request, if any, follows at once while HLDA lasts
                if (mem_req && s_hlda && !s_ahold) begin
                    ads_n <= 1'b0;
                    if (mem_lock) locked <= 1'b1;
                    else locked <= 1'b0;
                    s <= B_T1;
                end else if (mem_req && s_hlda) begin
                    s <= B_HOLD;
                end else begin
                    s <= B_IDLE;
                    if (!mem_lock) begin
                        HOLD <= 1'b0; own <= 1'b0; locked <= 1'b0;
                    end
                    if (!s_hlda) begin HOLD <= 1'b0; own <= 1'b0; end
                end
            end
            default: s <= B_IDLE;
            endcase
        end
    end

    assign a       = mem_addr[31:2];
    assign be_n    = ~mem_be;
    assign w_r     = mem_we;
    assign lock_n  = !locked;
    assign d_out   = mem_wdata;
    assign dp_out  = par(mem_wdata);
    assign ctl_oe  = own && s != B_BOFF;
    assign a_oe    = own && s != B_BOFF && !s_ahold;

    wire unused = &{1'b0, BS16_n, BREQ, s_port, irq_unused, mem_addr[1:0], cus_unused, rus_unused,
                    sysbus_unused};

endmodule

`default_nettype wire
