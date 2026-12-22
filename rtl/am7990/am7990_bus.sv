// am7990_bus.sv - the Am7990 core behind its real bus: the multiplexed
// DAL15..0 slave cycle (/CS, ADR, READ, /DAS, /READY) and the bus master
// cycle (/HOLD, /HLDA, ALE or /AS, /DAS, /READY, /DALI, /DALO, A23..16,
// /BM0 /BM1 or BYTE, /BUSAKO), with the TCLK and RCLK pins.
//
// Source: Am7990 LANCE Technical Manual (AMD 1986) sections 1.3, 1.5,
// 1.7 (pin descriptions), 1.8.5 (read and write sequences), 1.8.6
// (bursts); the Am79C90 data sheet figures 3, 4, 5-1 and 5-2 (slave and
// master timing, the same pins) and appendix B. doc/am7990.md has the
// list of what is placed in a T state without a document saying so.
//
// The core clock must be at least three times TCLK: TCLK and RCLK are
// pins here, brought in through two flops with every other input, and a
// rising edge of each is the core's `tick` and `rclk_en`. One master
// transfer is six TCLK periods T1..T6 plus wait states (manual 1.5):
//
//   T1  address on DAL15..0 and A23..16, READ, the byte pins; ALE high
//       (ACON=0) or /AS low (ACON=1); /DALO low
//   T2  ALE low or /AS high: the address is latched; it stays on DAL
//   T3  write: data on DAL, /DALO stays low; read: DAL released, /DALO
//       high
//   T4  /DAS low; read: /DALI low. Repeated (a wait state, 100 ns) until
//       /READY is seen low
//   T5  /DAS low; at its end a read takes DAL
//   T6  /DAS high; write data still on DAL; /DALI and /DALO go high
//
// Within a burst (the core's `mem_hold`) the next T1 follows T6; a
// single transfer releases /HOLD after T6 (1.8.6: descriptor and
// initialization accesses are single word DMA cycles, one per HOLD).
//
// /READY not seen within 25.6 us of the address (256 TCLK) is a memory
// error (MERR), reported to the core on its `mem_err`.
//
// Slave: /DAS falling with /CS low makes one register access with ADR,
// READ and DAL as they are then; /READY is pulled on the next TCLK and
// let go when /DAS rises; a read drives DAL while /CS, READ and /DAS
// stay asserted.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module am7990_bus (
    input  var logic        clk,
    input  var logic [15:0] seed,       // backoff generator value at reset (not a pin)

    input  var logic        reset_n,    // /RESET
    input  var logic        tclk,       // TCLK
    input  var logic        rclk,       // RCLK
    input  var logic        rx,
    input  var logic        rena,
    input  var logic        clsn,
    output var logic        tx,
    output var logic        tena,

    input  var logic        cs_n,       // /CS
    input  var logic        adr,        // ADR
    input  var logic        read_in,    // READ (input as a slave)
    output var logic        read_out,
    output var logic        read_oe,
    input  var logic        das_n_in,   // /DAS (input as a slave)
    output var logic        das_n_out,
    output var logic        das_n_oe,
    input  var logic [15:0] dal_in,
    output var logic [15:0] dal_out,
    output var logic        dal_oe,
    output var logic [7:0]  a_out,      // A23..16
    output var logic        a_oe,
    output var logic        ale_out,    // ALE or /AS
    output var logic        ale_oe,
    output var logic        dali_n_out, // /DALI
    output var logic        dalo_n_out, // /DALO
    output var logic        dalx_oe,
    output var logic        pin15_out,  // /BM0 (BCON=0) or BYTE (BCON=1)
    output var logic        pin15_oe,
    output var logic        pin16_out,  // /BM1 (BCON=0) or /BUSAKO (BCON=1)
    output var logic        pin16_oe,
    input  var logic        hold_n_in,  // /HOLD or /BUSRQ, the pin's level
    output var logic        hold_pull,  // 1 = pulling /HOLD (/BUSRQ) low
    input  var logic        hlda_n,     // /HLDA
    input  var logic        ready_n_in, // /READY (input as a master)
    output var logic        ready_pull, // 1 = pulling /READY low (slave)
    output var logic        intr_pull   // 1 = pulling /INTR low
);
    // ---- every input through the same two flops ----
    // {tclk, rclk, rx, rena, clsn, cs_n, adr, read, das_n, hold_n, hlda_n, ready_n, dal}
    localparam int unsigned W = 12 + 16;
    logic [W-1:0] s1, s2;
    logic         tclk_q, rclk_q, rst_s1, rst_s2;
    always_ff @(posedge clk) begin
        s1 <= {tclk, rclk, rx, rena, clsn, cs_n, adr, read_in, das_n_in,
               hold_n_in, hlda_n, ready_n_in, dal_in};
        s2 <= s1;
        tclk_q <= s2[W-1];
        rclk_q <= s2[W-2];
        rst_s1 <= !reset_n;
        rst_s2 <= rst_s1;
    end
    wire        rst      = rst_s2;
    wire        tick     = s2[W-1] && !tclk_q;
    wire        rclk_en  = s2[W-2] && !rclk_q;
    wire        rx_s     = s2[W-3];
    wire        rena_s   = s2[W-4];
    wire        clsn_s   = s2[W-5];
    wire        cs_s     = !s2[W-6];
    wire        adr_s    = s2[W-7];
    wire        read_s   = s2[W-8];
    wire        das_s    = !s2[W-9];
    wire        hold_hi  = s2[W-10];
    wire        hlda_s   = !s2[W-11];
    wire        ready_s  = !s2[W-12];
    wire [15:0] dal_s    = s2[15:0];

    // ---- the core ----
    logic        owned;          // the chip has the bus (HOLD granted)
    logic        master;         // inside a transfer, T1..T6
    logic        reg_stb;
    logic [15:0] reg_dout;
    logic        reg_dout_oe;
    logic        acon, bcon;      // BSWP acts inside the core
    logic        mem_req, mem_wr, mem_hold, mem_done, mem_err;
    logic [23:0] mem_addr;
    logic [1:0]  mem_be;
    logic [15:0] mem_wdata, mem_rdata;

    am7990 core (
        .clk, .rst, .tick, .seed,
        .reg_cs(cs_s && !owned && !rst), .reg_stb, .reg_adr(adr_s), .reg_read(read_s),
        .reg_din(dal_s), .reg_dout, .reg_dout_oe, .intr_pull,
        .csr3_bswp(), .csr3_acon(acon), .csr3_bcon(bcon),
        .mem_req, .mem_wr, .mem_addr, .mem_be, .mem_wdata, .mem_hold,
        .mem_rdata, .mem_done, .mem_err,
        .tx, .tena, .rx(rx_s), .rclk_en, .rena(rena_s), .clsn(clsn_s)
    );

    // ---- slave cycle ----
    logic das_q, sl_act, sl_ready;
    always_ff @(posedge clk) begin
        das_q <= das_s;
        if (rst) begin
            sl_act <= 1'b0; sl_ready <= 1'b0;
        end else begin
            if (reg_stb) sl_act <= 1'b1;
            else if (sl_act && tick) sl_ready <= 1'b1;
            if (!das_s) begin sl_act <= 1'b0; sl_ready <= 1'b0; end
        end
    end
    // one access, on the clock /DAS is seen falling with /CS low; /CS
    // must not be asserted while the chip is the master (manual 1.7 CS)
    assign reg_stb    = !rst && das_s && !das_q && cs_s && !owned && !sl_act;
    assign ready_pull = sl_ready;

    // ---- master cycle ----
    typedef enum logic [3:0] {
        M_IDLE, M_REQ, M_T1, M_T2, M_T3, M_T4, M_T5, M_T6, M_GAP
    } mst_t;
    mst_t       mst;
    logic       c_wr;
    logic [23:0] c_addr;
    logic [1:0] c_be;
    logic [15:0] c_wdata;
    logic [8:0] tmo;
    logic       hold_gap;     // mem_hold fell since this transfer began: the burst is over

    assign master = (mst != M_IDLE) && (mst != M_REQ) && (mst != M_GAP);

    always_ff @(posedge clk) begin
        mem_done <= 1'b0;
        mem_err  <= 1'b0;
        if (rst) begin
            mst <= M_IDLE; tmo <= 9'd0; mem_rdata <= 16'd0;
            c_wr <= 1'b0; c_addr <= 24'd0; c_be <= 2'b00; c_wdata <= 16'd0;
        end else if (tick) begin
            case (mst)
            // /HOLD (/BUSRQ) only from a released bus: /HLDA high, and with
            // BCON=1 the pin itself high (manual 1.7 HOLD/BUSRQ)
            M_IDLE: if (mem_req && !hlda_s && (!bcon || hold_hi)) mst <= M_REQ;
            M_REQ:  if (!mem_req) mst <= M_IDLE;
                    else if (hlda_s) start_cycle();
            M_T1: mst <= M_T2;
            M_T2: mst <= M_T3;
            M_T3: mst <= M_T4;
            M_T4: if (ready_s) mst <= M_T5;
            M_T5: begin
                // a read takes DAL as /DAS rises (1.8.5)
                if (!c_wr) mem_rdata <= dal_s;
                mem_done <= 1'b1;
                mst <= M_T6;
            end
            M_T6: if (mem_hold && !hold_gap && mem_req) start_cycle();
                  else if (mem_hold && !hold_gap) mst <= M_GAP;
                  else mst <= M_IDLE;
            // inside a burst, waiting for the core's next transfer
            M_GAP: if (mem_req && !hold_gap) start_cycle();
                   else if (!mem_hold || hold_gap) mst <= M_IDLE;
            default: mst <= M_IDLE;
            endcase
            if (mst == M_T1 || mst == M_T2 || mst == M_T3 || mst == M_T4) begin
                if (tmo == 9'd255) begin
                    mem_err <= 1'b1; mst <= M_IDLE;
                end else tmo <= tmo + 9'd1;
            end
        end
        if (!mem_hold) hold_gap <= 1'b1;
        if (rst) hold_gap <= 1'b0;
        // the core gave up the request (STOP): end the cycle
        if (!rst && !mem_req && master && mst != M_T6) mst <= M_IDLE;
    end

    task automatic start_cycle();
        mst <= M_T1; tmo <= 9'd0; hold_gap <= !mem_hold;
        c_wr <= mem_wr; c_addr <= mem_addr; c_be <= mem_be; c_wdata <= mem_wdata;
    endtask

    // ---- pins ----
    wire in_t1   = (mst == M_T1);
    wire addr_ph = (mst == M_T1) || (mst == M_T2);
    wire data_ph = (mst == M_T4) || (mst == M_T5);
    assign owned = master || (mst == M_GAP && hlda_s);

    assign hold_pull = (mst != M_IDLE) && !rst;
    assign a_out   = c_addr[23:16];
    assign a_oe    = owned;
    assign read_out = !c_wr;
    assign read_oe = owned;
    assign ale_out = acon ? !in_t1 : in_t1;
    assign ale_oe  = owned;
    assign das_n_out = !data_ph;
    assign das_n_oe  = owned;
    assign dalx_oe   = owned;
    assign dali_n_out = !(!c_wr && data_ph);
    assign dalo_n_out = !(addr_ph || (c_wr && master));
    // DAL: the address in T1 and T2, write data from T3 on; a slave read
    // (the core's dout_oe) while /CS and /DAS are asserted on the pins as
    // well, so the drivers turn off as /DAS rises, not two clocks later
    wire slave_rd = reg_dout_oe && das_s && !cs_n && !das_n_in;
    assign dal_out = master ? (addr_ph ? c_addr[15:0] : c_wdata) : reg_dout;
    assign dal_oe  = (master && (addr_ph || c_wr)) || slave_rd;
    // byte pins (1.7): BCON=0 /BM0 /BM1 low select DAL7..0 / DAL15..8;
    // BCON=1 BYTE high for a byte transfer (DAL00 says which), and
    // /BUSAKO low when /HLDA arrives and the chip is not asking for the bus
    assign pin15_out = bcon ? (c_be != 2'b11) : !c_be[0];
    assign pin15_oe  = owned;
    assign pin16_out = bcon ? !(hlda_s && mst == M_IDLE) : !c_be[1];
    assign pin16_oe  = bcon ? !rst : owned;
endmodule

`default_nettype wire
