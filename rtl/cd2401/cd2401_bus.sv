// cd2401_bus.sv - the CD2401 core behind its slave bus cycle, as pins.
//
// The bus is asynchronous to CLK (data sheet 227-04631-0, 5.1: "a
// synchronous device with an asynchronous bus interface"):
//
// * A host cycle begins with CS* and DS* low; R/W* says which way,
//   SIZ[1:0] how wide (table 1: 01 byte, 10 16-bit; 00 and 11 -- 32 bits,
//   three bytes -- are answered with DTACK* and do nothing, note 1).
//   DTACK* falls when the access is complete and is released when DS*
//   rises (5.1.1). DATEN* is low while CS* and DS* are, DATDIR* while CS*
//   is, low meaning towards the system (table 1); both float otherwise.
// * With BYTESWAP low (Motorola), a byte at an even address is on
//   A/D[15:8], at an odd one on A/D[7:0] (5.1.2). A read drives all
//   sixteen data bits (5.6.1), so a byte is on both halves.
// * An acknowledge is IACKIN* and DS* low with CS* high (5.2.4); A[6:0]
//   are compared with the PILRs. Taken, the vector is on A/D[7:0] and
//   DTACK* falls; not taken, the cycle goes out on IACKOUT* and DTACK* is
//   never asserted (5.2.5.1), which the board has to time out.
// * CLK is a pin: its synchronised rising edge is the core's clock
//   enable, so the FPGA clock must be several times CLK. BUSCLK is CLK
//   divided by two, held low during RESET* (figure 17).
//
// Every bus pin goes through the same two synchronising flops, so they
// stay aligned; A/D[15:0] with them, so write data is sampled with the
// strobes. The core sees one access per cycle. `por` is the FPGA's own
// reset, not a pin. BYTESWAP high (the Intel map) and the DMA master
// side (BR*, BGACK*, AS* as an output, ADLD*, AEN*, BERR*) are gaps:
// with no bus request BGOUT* follows BGIN* (table 1).
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module cd2401_bus #(
    parameter logic [7:0]  GFRCR_REV = 8'h0d,
    parameter int unsigned INIT_CLKS = 1024,
    parameter int unsigned CMD_CLKS  = 32
) (
    input  var logic        clk,
    input  var logic        por,        // FPGA reset, active high; not a pin

    input  var logic        clk_pin,    // CLK
    input  var logic        reset_n,    // RESET*
    output var logic        busclk,     // BUSCLK

    input  var logic        cs_n,
    input  var logic        ds_n,
    input  var logic        rw,         // R/W*: 1 = read
    input  var logic [1:0]  siz,
    input  var logic [7:0]  a,
    input  var logic [15:0] ad_in,
    output var logic [15:0] ad_out,
    output var logic        ad_oe,
    output var logic        dtack_pull, // 1 = pulling DTACK* low (open drain)
    output var logic        daten_n,
    output var logic        daten_oe,
    output var logic        datdir_n,
    output var logic        datdir_oe,
    input  var logic        iackin_n,
    output var logic        iackout_n,
    output var logic [3:1]  ireq_pull,  // 1 = pulling IREQn* low: 1 modem, 2 tx, 3 rx
    input  var logic        bgin_n,
    output var logic        bgout_n,

    input  var logic [3:0]  rxd,
    output var logic [3:0]  txd,
    input  var logic [3:0]  cts_n,
    input  var logic [3:0]  dcd_n,
    input  var logic [3:0]  dsr_n,
    input  var logic [3:0]  txcin,
    input  var logic [3:0]  rxcin,
    output var logic [3:0]  rts_n,
    output var logic [3:0]  dtr_n
);
    // {reset_n, cs_n, ds_n, rw, siz, a, iackin_n, ad}: 1+1+1+1+2+8+1+16
    logic [30:0] s1, s2;
    always_ff @(posedge clk) begin
        s1 <= {reset_n, cs_n, ds_n, rw, siz, a, iackin_n, ad_in};
        s2 <= s1;
    end
    wire        reset_s = s2[30];
    wire        cs_s    = !s2[29];
    wire        ds_s    = !s2[28];
    wire        rw_s    = s2[27];
    wire [1:0]  siz_s   = s2[26:25];
    wire [7:0]  a_s     = s2[24:17];
    wire        iack_s  = !s2[16];
    wire [15:0] ad_s    = s2[15:0];

    logic clk_en;
    rc_sync u_clk (.clk, .rst(por), .tick(1'b1), .pin(clk_pin), .level(), .now(),
                   .rise(clk_en), .fall());
    wire rst = por || !reset_s;

    always_ff @(posedge clk) begin
        if (rst) busclk <= 1'b0;
        else if (clk_en) busclk <= !busclk;
    end

    // ---- the cycle ----------------------------------------------------------

    typedef enum logic [2:0] { IDLE, HOST, IACK, DONE, PASS } st_t;
    st_t st;
    logic        req, we, wide, iack_req, ack, iack_ack, iack_hit;
    logic [7:0]  addr, iack_vec;
    logic [15:0] wdata, rdata, dout;
    logic        rd_cyc, iack_cyc;

    always_ff @(posedge clk) begin
        if (rst) begin
            st <= IDLE; req <= 1'b0; iack_req <= 1'b0; we <= 1'b0; wide <= 1'b0;
            addr <= '0; wdata <= '0; dout <= '0; rd_cyc <= 1'b0; iack_cyc <= 1'b0;
        end else begin
            case (st)
                IDLE: if (cs_s && ds_s) begin
                          rd_cyc <= rw_s; iack_cyc <= 1'b0;
                          if (siz_s == 2'b01 || siz_s == 2'b10) begin
                              req   <= 1'b1;
                              we    <= !rw_s;
                              wide  <= siz_s == 2'b10;
                              addr  <= a_s;
                              // a byte at an even address on A/D[15:8] (5.1.2)
                              wdata <= (siz_s == 2'b10) ? ad_s :
                                       {8'h00, a_s[0] ? ad_s[7:0] : ad_s[15:8]};
                              st <= HOST;
                          end else begin
                              dout <= '0;
                              st <= DONE;            // DTACK*, no access (table 1)
                          end
                      end else if (iack_s && ds_s && !cs_s) begin
                          iack_req <= 1'b1;
                          addr     <= a_s;
                          rd_cyc   <= 1'b1; iack_cyc <= 1'b1;
                          st <= IACK;
                      end
                HOST: if (ack) begin
                          req  <= 1'b0;
                          dout <= wide ? rdata : {rdata[7:0], rdata[7:0]};
                          st   <= DONE;
                      end
                IACK: if (iack_ack) begin
                          iack_req <= 1'b0;
                          dout <= {iack_vec, iack_vec};
                          st   <= iack_hit ? DONE : PASS;
                      end
                default: if (!ds_s) st <= IDLE;   // DONE, PASS: until DS* rises
            endcase
        end
    end

    assign dtack_pull = st == DONE && ds_s;
    assign ad_out     = dout;
    assign ad_oe      = st == DONE && ds_s && rd_cyc;
    assign iackout_n  = !(st == PASS && ds_s && iack_s);
    assign daten_oe   = (cs_s && ds_s) || (st == DONE && iack_cyc && ds_s);
    assign daten_n    = 1'b0;
    assign datdir_oe  = cs_s || (st == DONE && iack_cyc && ds_s);
    assign datdir_n   = !(iack_cyc || rw_s);
    assign bgout_n    = bgin_n;

    // ---- the core -------------------------------------------------------------

    logic irq_mdm, irq_tx, irq_rx;
    logic dma_req;
    logic [3:0]      tx_char_valid;
    logic [3:0][7:0] tx_char;

    cd2401 #(.GFRCR_REV(GFRCR_REV), .INIT_CLKS(INIT_CLKS), .CMD_CLKS(CMD_CLKS)) u_core (
        .clk, .rst, .clk_en,
        .req, .we, .wide, .addr, .wdata, .ack, .rdata,
        .iack_req, .iack_addr(addr), .iack_ack, .iack_hit, .iack_vec,
        .irq_mdm, .irq_tx, .irq_rx,
        .rxd, .txd, .cts_n, .dcd_n, .dsr_n, .txcin, .rxcin, .rts_n, .dtr_n,
        .tx_char_valid, .tx_char,
        .rx_char_valid(4'b0000), .rx_char('0), .rx_char_ready(),
        // the DMA bus master has no pins here yet (BR*, BGACK*, ADLD*, AS*, AEN*, BERR*
        // are a gap, doc/cd2401.md): its cycles end in a bus error
        .dma_req(dma_req), .dma_we(), .dma_sz(), .dma_addr(), .dma_wdata(),
        .dma_ack(1'b0), .dma_err(dma_req), .dma_rdata(16'd0));

    assign ireq_pull = {irq_rx, irq_tx, irq_mdm};

    // the byte-level host side is not a package pin
    wire unused = ^{tx_char_valid, tx_char};
endmodule

`default_nettype wire
