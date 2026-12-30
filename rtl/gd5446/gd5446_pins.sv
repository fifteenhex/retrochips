// gd5446_pins.sv - the CL-GD5446 in its 208-pin PQFP.
//
// Pin numbers and names from the Preliminary Data Book's Tables 1-1 to
// 1-8, extracted by tools/pins/gd5446.sh (208 of 208; doc/gd5446.md).
// Drive types from the same tables: BIO = bidirectional tri-state, O-Z =
// tri-state output, OC = open collector, I = input, I/O = configured
// either way. No logic here but the pads: the bus cycle is
// gd5446_bus.sv, the chip is gd5446.sv.
//
// NOT DRIVEN HERE, and why: the DRAM interface (MD, MA, RAS#, CAS#, WE#)
// is the core's memory port in this project -- the board owns the array --
// so the DRAM pins are declared, named, and held inactive; a DRAM
// controller would be the block that drives them. The analog DAC outputs
// (RED, GREEN, BLUE, IREF, RSET) have no digital value; the pixel bus
// P[7:0] carries the pixel index. The GPIO/BIOS address bus (BIOSA,
// EROM#) and the V-Port pins are not modelled (gaps in the doc).
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module gd5446_pins (
    // PCI (Table 1-1)
    input  wire        pin43_clk,
    input  wire        pin51_rst_n,
    input  wire        pin53_idsel,
    input  wire        pin46_frame_n,
    input  wire        pin47_irdy_n,
    inout  wire        pin49_trdy_n,
    inout  wire        pin48_stop_n,
    inout  wire        pin50_par,
    inout  wire        pin65_devsel_n,
    inout  wire        pin19_intr_n,     // open collector
    inout  wire [31:0] ad,               // AD31..AD0: pins 54-63, 68-76, 78-82, 84-85, 87-92
    input  wire [3:0]  cbe_n,            // C/BE#3..0: pins 23, 22, 21, 20

    // video (Table 1-2)
    output wire        pin98_hsync,
    output wire        pin96_vsync,
    inout  wire        pin126_blank_n,
    inout  wire        pin125_dclk,
    inout  wire [7:0]  pbus,             // P7..P0: pins 118, 117, 116, 115, 113, 112, 111, 110
    input  wire        pin122_esync_n,
    input  wire        pin120_evideo_n,
    input  wire        pin123_edclk_n,
    input  wire        pin94_rset,       // analog
    input  wire        pin103_iref,      // analog
    output wire        pin102_red,       // analog: a digital placeholder, the MSB
    output wire        pin101_green,
    output wire        pin100_blue,

    // display memory (Table 1-3), held inactive
    inout  wire [63:0] md,               // MD63..MD0
    output wire [9:0]  ma,               // MA9..MA0: pins 190, 189-182, 180
    output wire [7:0]  cas_n,            // CAS7#..CAS0#: pins 166, 179, 200, 3, 135, 145, 156, 4
    output wire [1:0]  ras_n,            // RAS1#, RAS0#: pins 168, 169
    output wire        pin167_we_n,

    // miscellaneous (Table 1-6) and clocks (Table 1-7)
    inout  wire        pin106_ddcdat,    // open drain, 1 k pull-up on the board
    inout  wire        pin107_ddcclk,
    input  wire        pin105_twr_n,     // must be pulled up
    output wire        pin109_ovrw_n,
    input  wire        pin17_osc,        // 14.31818 MHz reference
    output wire        pin14_xtal,
    inout  wire        pin16_mclk,
    output wire [15:0] biosa,            // BIOSA15..0: pins 42, 41, 40, 37-34, 32-24
    output wire        pin33_erom_n,

    // the core's display memory port, for the board that owns the array
    output wire        m_req,
    output wire        m_we,
    output wire [18:0] m_addr,
    output wire [7:0]  m_be,
    output wire [63:0] m_wdata,
    input  wire        m_ack,
    input  wire [63:0] m_rdata
    // Pins 38, 39, 44, 45, 66, 108: Reserved. Power: VDD1-6 (1, 64, 83,
    // 121, 146, 178), VSS1-13 (18, 52, 67, 77, 86, 104, 124, 136, 150,
    // 165, 181, 195, 208), MCLKVDD/VSS (13, 15), VCLKVDD/VSS (95, 93),
    // DACVDD (99, 114), DACVSS (97, 119).
);

    logic        rst;
    logic [31:0] ad_out;
    logic        ad_oe, par_out, par_oe, trdy_n, trdy_oe, stop_n, stop_oe, devsel_n, devsel_oe;
    logic        h_req, h_we, h_ack;
    logic [2:0]  h_space;
    logic [24:0] h_addr;
    logic [3:0]  h_be;
    logic [31:0] h_wdata, h_rdata;
    logic [6:0]  bar0;
    logic [19:0] bar1;
    logic        mem_en, io_en;
    logic        pix_de, pix_hs, pix_vs, pix_blank, frame;
    logic [23:0] pix_rgb;
    logic [15:0] underruns;
    logic [6:0]  vclk_num, vclk_den;
    logic        vclk_ps, vclk_mclk;
    logic [5:0]  mclk_div;
    logic        intr_pull, ddc_scl_pull, ddc_sda_pull;

    assign rst = !pin51_rst_n;

    gd5446_bus u_bus (
        .clk(pin43_clk), .rst_n(pin51_rst_n),
        .frame_n(pin46_frame_n), .irdy_n(pin47_irdy_n), .idsel(pin53_idsel),
        .ad_in(ad), .cbe_n(cbe_n),
        .ad_out(ad_out), .ad_oe(ad_oe), .par_out(par_out), .par_oe(par_oe),
        .trdy_n(trdy_n), .trdy_oe(trdy_oe), .stop_n(stop_n), .stop_oe(stop_oe),
        .devsel_n(devsel_n), .devsel_oe(devsel_oe),
        .bar0(bar0), .bar1(bar1), .mem_en(mem_en), .io_en(io_en),
        .h_req(h_req), .h_space(h_space), .h_addr(h_addr), .h_we(h_we), .h_be(h_be),
        .h_wdata(h_wdata), .h_ack(h_ack), .h_rdata(h_rdata)
    );

    gd5446 u_core (
        .clk(pin43_clk), .rst(rst), .pclk_en(1'b1),
        .h_req(h_req), .h_space(h_space), .h_addr(h_addr), .h_we(h_we), .h_be(h_be),
        .h_wdata(h_wdata), .h_ack(h_ack), .h_rdata(h_rdata),
        .m_req(m_req), .m_we(m_we), .m_addr(m_addr), .m_be(m_be), .m_wdata(m_wdata),
        .m_ack(m_ack), .m_rdata(m_rdata),
        .pix_de(pix_de), .pix_hs(pix_hs), .pix_vs(pix_vs), .pix_blank(pix_blank),
        .pix_rgb(pix_rgb), .frame(frame), .fifo_underruns(underruns),
        .vclk_num(vclk_num), .vclk_den(vclk_den), .vclk_ps(vclk_ps), .vclk_mclk(vclk_mclk),
        .mclk_div(mclk_div),
        .intr_pull(intr_pull),
        .ddc_scl_in(pin107_ddcclk), .ddc_sda_in(pin106_ddcdat),
        .ddc_scl_pull(ddc_scl_pull), .ddc_sda_pull(ddc_sda_pull),
        .pci_bar0(bar0), .pci_bar1(bar1), .pci_mem_en(mem_en), .pci_io_en(io_en),
        .scan_hold(1'b0), .mir_cr(), .mir_sr(), .mir_ar(), .mir_crv(), .mir_misc(), .mir_hdr(),
        .mir_pixmask(), .mir_cur_x(), .mir_cur_y(), .mir_pal_a(9'd0), .mir_pal_d()
    );

    // PCI pads: tri-state, driven only in our cycles
    assign ad             = ad_oe     ? ad_out   : 32'bz;
    assign pin50_par      = par_oe    ? par_out  : 1'bz;
    assign pin49_trdy_n   = trdy_oe   ? trdy_n   : 1'bz;
    assign pin48_stop_n   = stop_oe   ? stop_n   : 1'bz;
    assign pin65_devsel_n = devsel_oe ? devsel_n : 1'bz;
    // open collector: pull, never drive high
    assign pin19_intr_n   = intr_pull ? 1'b0 : 1'bz;
    assign pin106_ddcdat  = ddc_sda_pull ? 1'b0 : 1'bz;
    assign pin107_ddcclk  = ddc_scl_pull ? 1'b0 : 1'bz;

    // video: the syncs and blanking as outputs (the feature-connector
    // input configuration, GR17[3], is a gap), the pixel index on P
    assign pin98_hsync    = pix_hs;
    assign pin96_vsync    = pix_vs;
    assign pin126_blank_n = !pix_blank;
    assign pin125_dclk    = pin43_clk;
    assign pbus           = pix_rgb[7:0];
    assign pin102_red     = pix_rgb[23];
    assign pin101_green   = pix_rgb[15];
    assign pin100_blue    = pix_rgb[7];

    // DRAM pins held inactive: the array is behind the memory port
    assign md          = 64'bz;
    assign ma          = 10'd0;
    assign cas_n       = 8'hFF;
    assign ras_n       = 2'b11;
    assign pin167_we_n = 1'b1;

    // clocks and the rest
    assign pin14_xtal    = !pin17_osc;
    assign pin16_mclk    = 1'bz;
    assign pin109_ovrw_n = 1'b1;
    assign biosa         = 16'd0;
    assign pin33_erom_n  = 1'b1;

    logic _unused;
    assign _unused = &{1'b0, pix_de, frame, underruns, vclk_num, vclk_den, vclk_ps, vclk_mclk, mclk_div,
                       pin122_esync_n, pin120_evideo_n, pin123_edclk_n, pin94_rset, pin103_iref,
                       pin105_twr_n, pix_rgb[22:16], pix_rgb[14:8]};

endmodule
