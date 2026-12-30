// gd5446.sv - Cirrus Logic CL-GD5446 VGA GUI controller, functional core.
//
// Source: the CL-GD5446 Technical Reference Manual, November 1996
// (385446-002); doc/gd5446.md has every fact with its page, and the list
// of what is a gap and what no document settles.
//
// WHAT THIS IS. The host side of the chip (PCI target cycles to the
// registers, the frame buffer apertures and the configuration space), the
// register file (VGA core, chapter 4; BitBLT extension, chapter 5;
// miscellaneous extension, chapter 8; PCI configuration, chapter 7), the
// palette DAC with the Hidden DAC register, the BitBLT engine
// (gd5446_blt.sv), and the display pipeline: CRTC timing, display FIFO,
// packed-pixel formatting and the hardware cursor (gd5446_scan.sv). The
// video window, video capture and the V-Port are not modelled (their
// registers store and read back). Text and 16-colour planar VGA are not
// displayed either: this is the chip as an RTG card uses it.
//
// ONE CLOCK, ONE ENABLE. Everything runs on `clk`. `pclk_en` is the pixel
// clock (DCLK) as an enable, one per pixel; a host driving this core as a
// model holds it high and gets a pixel a clock. The host bus has no clock
// of its own either: an access is `h_req` held until `h_ack`.
//
// THE HOST PORT is the chip's PCI target side with the address already
// decoded into one of five spaces (the board's bridge decides which
// window is which, so the BARs are stored here but decode nothing):
//
//   h_space 0  I/O space, h_addr[9:0] = the port (3B0h-3DFh)
//           1  BAR0: the 32-Mbyte display memory window (h_addr[24:0]).
//              Bits 23:22 select the byte-swapping aperture (Table 9-6:
//              0 none, 1 swap within words, 2 within dwords, 3 the YUV
//              planar-assist aperture, modelled as 0); bit 24 selects
//              the system-to-screen BitBLT half (Revision B, GR31[6]).
//           2  BAR1: VGA registers at +00h-1Fh (Table 9-3) and the
//              memory-mapped BitBLT registers at +100h (Table 9-4).
//           3  PCI configuration space, h_addr[7:0]
//           4  the legacy A0000h-BFFFFh window, h_addr[16:0]: the VGA
//              window (GR6[3:2], GR9/GRA/GRB), the memory-mapped BitBLT
//              block at B8000h (SR17[2], SR17[6] = 0) and the BC000h
//              BitBLT system aperture (GR31[6], Revision A).
//
// Data lanes are PCI lanes: h_wdata[7:0] is the byte at h_addr & ~3,
// h_be[0] enables it. A multi-byte I/O access is performed one lane at a
// time in address order, which is how `out dx,ax` writes an index and its
// data in one cycle (TRM 9-4).
//
// THE MEMORY PORT is the chip's DRAM: 64 bits wide, qword addressed, a
// request held until `m_ack`. The board (or a testbench) owns the array,
// so a machine can put the frame buffer wherever it has memory.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module gd5446 #(
    parameter int VRAM_MB  = 4,         // 1, 2 or 4
    parameter bit INTR_PIN = 1'b1,      // CF14: pull-down on MD62, INTR# claimed
    parameter logic [7:0] PCI_REV = 8'h45  // PCI08[7:0]; the TRM says never to depend on it
) (
    input  var logic        clk,
    input  var logic        rst,
    input  var logic        pclk_en,

    // host (PCI target) port
    input  var logic        h_req,
    input  var logic [2:0]  h_space,
    input  var logic [24:0] h_addr,
    input  var logic        h_we,
    input  var logic [3:0]  h_be,
    input  var logic [31:0] h_wdata,
    output var logic        h_ack,
    output var logic [31:0] h_rdata,

    // display memory
    output var logic        m_req,
    output var logic        m_we,
    output var logic [18:0] m_addr,     // qword address, 4 Mbytes
    output var logic [7:0]  m_be,
    output var logic [63:0] m_wdata,
    input  var logic        m_ack,
    input  var logic [63:0] m_rdata,

    // video
    output var logic        pix_de,     // active display, pix_rgb valid
    output var logic        pix_hs,     // HSYNC, polarity as MISC[6]
    output var logic        pix_vs,     // VSYNC, polarity as MISC[7]
    output var logic        pix_blank,  // BLANK# active (border or blanking)
    output var logic [23:0] pix_rgb,
    output var logic        frame,      // one clock at the start of vertical sync
    output var logic [15:0] fifo_underruns,

    // clock synthesiser settings (the board owns the PLLs)
    output var logic [6:0]  vclk_num,   // selected by MISC[3:2]
    output var logic [6:0]  vclk_den,
    output var logic        vclk_ps,    // post-scalar, divide by 2
    output var logic        vclk_mclk,  // SR1F[6]: VCLK taken from MCLK
    output var logic [5:0]  mclk_div,   // SR1F[5:0], MCLK = ref * div / 8

    // pins
    output var logic        intr_pull,  // INTR# pulling low
    input  var logic        ddc_scl_in,
    input  var logic        ddc_sda_in,
    output var logic        ddc_scl_pull,
    output var logic        ddc_sda_pull,

    // the configuration the bus layer decodes with
    output var logic [6:0]  pci_bar0,
    output var logic [19:0] pci_bar1,
    output var logic        pci_mem_en,
    output var logic        pci_io_en,

    // for a host that draws the picture itself (smol68k's Picasso IV puts
    // the display memory in host DRAM and the host scans it out):
    // scan_hold stops the display fetch's memory requests (the timing,
    // sync, interrupt and status bits run on as before; only the pixels
    // are lost, as in an underrun), and the mir_* ports show the registers
    // the picture is made from. Tie scan_hold 0 for the chip as it was.
    input  var logic         scan_hold,
    output var logic [511:0] mir_cr,        // CR00-CR3F, byte i at [8i+7:8i]
    output var logic [255:0] mir_sr,        // SR00-SR1F
    output var logic [255:0] mir_ar,        // AR00-AR1F
    output var logic [127:0] mir_crv,       // CR50-CR5F (CR51[3] is the video capture enable)
    output var logic [7:0]   mir_misc,
    output var logic [7:0]   mir_hdr,       // the hidden DAC register
    output var logic [7:0]   mir_pixmask,
    output var logic [10:0]  mir_cur_x,     // the hardware cursor's position
    output var logic [10:0]  mir_cur_y,
    input  var logic [8:0]   mir_pal_a,     // 0-255 the palette, 256 + n the extended entry n
    output var logic [17:0]  mir_pal_d      // {R, G, B} 6 bits each, a clock after mir_pal_a
);

    localparam int VRAM_BYTES = VRAM_MB * 1024 * 1024;
    localparam logic [21:0] VRAM_MASK = 22'(VRAM_BYTES - 1);

    // ---- register file ---------------------------------------------------

    // (public_flat_rd: the C model reads these for its own rendering of
    // the frame, without an access; nothing writes them from outside)
    logic [7:0] sr [0:31] /* verilator public_flat_rd */;
    logic [7:0] gr [0:63] /* verilator public_flat_rd */;
    logic [7:0] cr [0:63] /* verilator public_flat_rd */;
    // CR50-CR5F: the video capture and video window registers (chapter 6),
    // stored and read back, not acted on (doc/gd5446.md, gaps)
    logic [7:0] crv [0:15];
    logic [7:0] ar [0:31];
    logic [7:0] misc /* verilator public_flat_rd */, fc;
    logic [7:0] hdr /* verilator public_flat_rd */, pixmask /* verilator public_flat_rd */;
    logic [4:0] srx;
    logic [5:0] grx /* verilator public_flat_rd */;
    // SEVEN bits, though 4.20 gives CRX as [5:0]: CR50-CR5E exist, and
    // with six bits CR57 lands on CR17 (Picasso96 writes CR50-CR5E)
    logic [6:0] crx;
    logic [4:0] arx;
    logic       ar_ff;          // attribute index/data flip-flop, 1 = data next
    logic       ar_disp;        // ARX bit 5
    logic [2:0] hdr_cnt;        // reads of 3C6 in succession
    logic [2:0] cur_x_lo /* verilator public_flat_rd */, cur_y_lo /* verilator public_flat_rd */;
    logic [2:0] srx_hi;         // bits 7:5 of the last SRX write
    logic       sr6_key;        // 12h written to SR6

    // the palette DAC
    logic [17:0] pal [0:255] /* verilator public_flat_rd */;
    logic [17:0] pal_x [0:15] /* verilator public_flat_rd */;  // the extended entries (SR12[1])
    logic [7:0]  dac_waddr, dac_raddr;
    logic [1:0]  dac_sub;       // component counter
    logic        dac_rd;        // DAC state: 1 = read sequence
    logic [5:0]  dac_r, dac_g;  // components collected before the third write

    // PCI configuration (the BARs and enables are output ports)
    logic        pci_shadow;
    logic [17:0] pci_rom;       // bits 31:14
    logic        pci_rom_en;
    logic [7:0]  pci_intline;

    // interrupt
    logic        vint_flag;

    // ---- memory arbiter -----------------------------------------------------
    //
    // Three clients: the display fetch (sr_), the host (hr_) and the
    // BitBLT engine (br_). Display first, host second, blitter last; a
    // grant holds until the ack.

    logic        sr_req, sr_we;
    logic [18:0] sr_addr;
    logic [7:0]  sr_be;
    logic [63:0] sr_wdata;
    logic        sr_ack;

    logic        hr_req, hr_we;
    logic [18:0] hr_addr;
    logic [7:0]  hr_be;
    logic [63:0] hr_wdata;
    logic        hr_ack;

    logic        br_req, br_we;
    logic [18:0] br_addr;
    logic [7:0]  br_be;
    logic [63:0] br_wdata;
    logic        br_ack;

    logic [1:0]  grant;         // 0 none, 1 scan, 2 host, 3 blt
    logic        busy;

    always_ff @(posedge clk) begin
        if (rst) begin
            grant <= 2'd0;
            busy  <= 1'b0;
        end else if (!busy) begin
            if (sr_req && !scan_hold) begin grant <= 2'd1; busy <= 1'b1; end
            else if (hr_req) begin grant <= 2'd2; busy <= 1'b1; end
            else if (br_req) begin grant <= 2'd3; busy <= 1'b1; end
        end else if (m_ack) begin
            busy <= 1'b0;
        end
    end

    always_comb begin
        m_req   = busy;
        case (grant)
            2'd1:    begin m_we = sr_we; m_addr = sr_addr; m_be = sr_be; m_wdata = sr_wdata; end
            2'd2:    begin m_we = hr_we; m_addr = hr_addr; m_be = hr_be; m_wdata = hr_wdata; end
            2'd3:    begin m_we = br_we; m_addr = br_addr; m_be = br_be; m_wdata = br_wdata; end
            default: begin m_we = 1'b0;  m_addr = '0;      m_be = '0;    m_wdata = '0; end
        endcase
        sr_ack = busy && grant == 2'd1 && m_ack;
        hr_ack = busy && grant == 2'd2 && m_ack;
        br_ack = busy && grant == 2'd3 && m_ack;
    end

    // ---- the BitBLT engine -------------------------------------------------

    logic        blt_busy /* verilator public_flat_rd */;
    logic        blt_sys_rdy, blt_sys_want, blt_done;
    logic        blt_start, blt_reset, blt_sys_wr;
    logic        blt_buf_valid;   // GR31[4]
    logic [7:0]  gr_w [0:63];     // the working copy latched at start

    gd5446_blt u_blt (
        .clk(clk), .rst(rst),
        .start(blt_start), .kill_blt(blt_reset), .busy(blt_busy), .done(blt_done),
        .pause(gr[6'h31][5]),
        .fg({gr_w[6'h15], gr_w[6'h13], gr_w[6'h11], gr_w[6'h01]}),
        .bg({gr_w[6'h14], gr_w[6'h12], gr_w[6'h10], gr_w[6'h00]}),
        .width({gr_w[6'h21][4:0], gr_w[6'h20]}),
        .height({gr_w[6'h23][2:0], gr_w[6'h22]}),
        .dpitch({gr_w[6'h25][4:0], gr_w[6'h24]}),
        .spitch({gr_w[6'h27][4:0], gr_w[6'h26]}),
        .dst({gr_w[6'h2A][5:0], gr_w[6'h29], gr_w[6'h28]}),
        .src({gr_w[6'h2E][5:0], gr_w[6'h2D], gr_w[6'h2C]}),
        .clip(gr_w[6'h2F]),
        .mode(gr_w[6'h30]),
        .rop(gr_w[6'h32]),
        .modeext(gr_w[6'h33]),
        .transp({gr_w[6'h35], gr_w[6'h34]}),
        .lane_mask(gr[6'h0B][2] ? sr[2] : 8'hFF),
        .vram_mask(VRAM_MASK),
        .sys_wr(blt_sys_wr), .sys_data(h_wdata), .sys_rdy(blt_sys_rdy), .sys_want(blt_sys_want),
        .m_req(br_req), .m_we(br_we), .m_addr(br_addr), .m_be(br_be),
        .m_wdata(br_wdata), .m_ack(br_ack), .m_rdata(m_rdata)
    );

    // ---- the display pipeline -----------------------------------------------

    logic [511:0] cr_flat, ar_flat;
    logic [255:0] sr_flat;
    always_comb begin
        for (int i = 0; i < 64; i++) cr_flat[8*i +: 8] = cr[i];
        for (int i = 0; i < 32; i++) sr_flat[8*i +: 8] = sr[i];
        for (int i = 0; i < 32; i++) ar_flat[8*i +: 8] = ar[i];
        ar_flat[511:256] = '0;
    end

    assign mir_cr      = cr_flat;
    always_comb for (int i = 0; i < 16; i++) mir_crv[8*i +: 8] = crv[i];
    assign mir_sr      = sr_flat;
    assign mir_ar      = ar_flat[255:0];
    assign mir_misc    = misc;
    assign mir_hdr     = hdr;
    assign mir_pixmask = pixmask;
    assign mir_cur_x   = {sr[5'h10], cur_x_lo};
    assign mir_cur_y   = {sr[5'h11], cur_y_lo};
    always_ff @(posedge clk)
        mir_pal_d <= mir_pal_a[8] ? pal_x[mir_pal_a[3:0]] : pal[mir_pal_a[7:0]];

    logic        scan_vs_start, scan_de, scan_vs;
    logic [9:0]  scan_line;
    logic [7:0]  pix_index;        // pixel into the DAC (palette modes)
    logic        pix_lookup;       // 1 = pix_index wants the palette
    logic [23:0] pix_direct;       // direct-colour pixel, already 8:8:8
    logic        pix_de_i, pix_hs_i, pix_vs_i, pix_blank_i;
    logic [1:0]  cur_sel;          // 0 none, 1 invert, 2 bg, 3 fg
    logic        border;

    gd5446_scan #(.VRAM_BYTES(VRAM_BYTES)) u_scan (
        .clk(clk), .rst(rst), .pclk_en(pclk_en),
        .cr_flat(cr_flat), .sr_flat(sr_flat), .ar_flat(ar_flat),
        .misc(misc), .hdr(hdr), .pixmask(pixmask),
        .cur_x({sr[5'h10], cur_x_lo}), .cur_y({sr[5'h11], cur_y_lo}),
        .m_req(sr_req), .m_we(sr_we), .m_addr(sr_addr), .m_be(sr_be),
        .m_wdata(sr_wdata), .m_ack(sr_ack), .m_rdata(m_rdata),
        .de(pix_de_i), .hs(pix_hs_i), .vs(pix_vs_i), .blank(pix_blank_i),
        .border(border), .vs_start(scan_vs_start),
        .line(scan_line),
        .pix_index(pix_index), .pix_lookup(pix_lookup), .pix_direct(pix_direct),
        .cur_sel(cur_sel),
        .underruns(fifo_underruns)
    );

    // The DAC: a registered lookup (a block RAM has a cycle of latency),
    // so every video output is delayed one pclk to match.
    logic [17:0] lut_q, lut_x0, lut_xf, lut_x2;
    logic [23:0] direct_q;
    logic        de_q, hs_q, vs_q, blank_q, lookup_q, border_q;
    logic [1:0]  cur_q;
    always_ff @(posedge clk) begin
        if (pclk_en) begin
            lut_q    <= pal[pix_index & pixmask];
            lut_x0   <= pal_x[0];
            lut_xf   <= pal_x[15];
            lut_x2   <= pal_x[2];
            direct_q <= pix_direct;
            de_q     <= pix_de_i;
            hs_q     <= pix_hs_i;
            vs_q     <= pix_vs_i;
            blank_q  <= pix_blank_i;
            lookup_q <= pix_lookup;
            border_q <= border;
            cur_q    <= cur_sel;
        end
    end

    function automatic logic [23:0] rgb18(input logic [17:0] p);
        rgb18 = {p[17:12], p[17:16], p[11:6], p[11:10], p[5:0], p[5:4]};
    endfunction

    logic [23:0] base_rgb;
    always_comb begin
        if (border_q)
            // the overscan colour: AR11 through the palette, or the extended
            // entry 2 when SR12[7] protects it
            base_rgb = sr[5'h12][7] ? rgb18(lut_x2) : rgb18(pal[ar[5'h11]]);
        else if (lookup_q)
            base_rgb = rgb18(lut_q);
        else
            base_rgb = direct_q;
        case (cur_q)
            2'd1:    pix_rgb = ~base_rgb;
            2'd2:    pix_rgb = rgb18(lut_x0);
            2'd3:    pix_rgb = rgb18(lut_xf);
            default: pix_rgb = base_rgb;
        endcase
        if (blank_q && !border_q) pix_rgb = 24'h0;
        pix_de    = de_q;
        pix_hs    = hs_q;
        pix_vs    = vs_q;
        pix_blank = blank_q;
    end

    assign frame   = scan_vs_start;
    assign scan_de = pix_de_i;
    assign scan_vs = pix_vs_i ^ misc[7];       // the sync's own state, not its pin polarity

    // ---- clocks and pins ----------------------------------------------------

    always_comb begin
        case (misc[3:2])
            2'd0: begin vclk_num = sr[5'h0B][6:0]; vclk_den = sr[5'h1B][7:1]; vclk_ps = sr[5'h1B][0]; end
            2'd1: begin vclk_num = sr[5'h0C][6:0]; vclk_den = sr[5'h1C][7:1]; vclk_ps = sr[5'h1C][0]; end
            2'd2: begin vclk_num = sr[5'h0D][6:0]; vclk_den = sr[5'h1D][7:1]; vclk_ps = sr[5'h1D][0]; end
            default: begin vclk_num = sr[5'h0E][6:0]; vclk_den = sr[5'h1E][7:1]; vclk_ps = sr[5'h1E][0]; end
        endcase
        vclk_mclk = sr[5'h1F][6];
        mclk_div  = sr[5'h1F][5:0];
        // INTR# only if the strap claims it and GR17[2] lets it out (9.13)
        // and only while CR11[5] (Disable Vertical Interrupt) is 0 (4.38)
        intr_pull = INTR_PIN && gr[6'h17][2] && !cr[6'h11][5] && vint_flag;
        // SR8 in DDC2B configuration (SR8[6] = 1): bit 1 and bit 0 are the
        // open-drain outputs, 0 = driven low
        ddc_sda_pull = sr[5'h08][6] && !sr[5'h08][1];
        ddc_scl_pull = sr[5'h08][6] && !sr[5'h08][0];
    end

    // ---- host port ------------------------------------------------------------

    typedef enum logic [2:0] {
        H_IDLE, H_LANE, H_MEM, H_SYS, H_ACK
    } hstate_t;
    hstate_t hst;
    logic [1:0]  lane;
    logic [31:0] rd;
    logic        blt_is_sys;         // system-to-screen BitBLT wants data

    // the port a lane hits, and which block of registers
    logic [9:0]  port_base;          // I/O port of lane 0
    logic        is_io, is_mmio, is_cfg, is_mem, is_sysap, is_vgawin;
    logic [21:0] mem_addr;           // byte address in display memory
    logic [1:0]  mem_swap;           // aperture: lane ^ swap
    logic [7:0]  mmio_base;          // offset of lane 0 into the MMIO block

    // decode, from the request as it stands
    always_comb begin
        is_io = 1'b0; is_mmio = 1'b0; is_cfg = 1'b0; is_mem = 1'b0;
        is_sysap = 1'b0; is_vgawin = 1'b0;
        port_base = 10'h3C0;
        mem_addr  = '0;
        mem_swap  = 2'd0;
        mmio_base = 8'h0;
        case (h_space)
            3'd0: begin
                is_io = 1'b1;
                port_base = h_addr[9:0];
            end
            3'd1: begin
                // BAR0. The top 256 bytes of populated memory are MMIO when
                // SR17[2] and SR17[6] (9.2.2); the second 16 Mbytes feed
                // a system-to-screen BitBLT (GR31[6], Revision B).
                if (h_addr[24]) begin
                    is_sysap = 1'b1;
                end else if (sr[5'h17][2] && sr[5'h17][6] &&
                             (h_addr[21:0] & VRAM_MASK) >= (VRAM_MASK - 22'd255)) begin
                    is_mmio   = 1'b1;
                    mmio_base = h_addr[7:0];
                end else begin
                    is_mem   = 1'b1;
                    mem_addr = h_addr[21:0] & VRAM_MASK;
                    case (h_addr[23:22])
                        2'd1:    mem_swap = 2'd1;
                        2'd2:    mem_swap = 2'd3;
                        default: mem_swap = 2'd0;
                    endcase
                end
            end
            3'd2: begin
                if (h_addr[11:8] == 4'h1) begin
                    is_mmio   = 1'b1;
                    mmio_base = h_addr[7:0];
                end else if (h_addr[11:5] == 7'd0) begin
                    is_io     = 1'b1;
                    port_base = 10'h3C0 + {5'd0, h_addr[4:0]};
                end
            end
            3'd3: is_cfg = 1'b1;
            default: begin
                // A0000h + h_addr[16:0]
                if (sr[5'h17][2] && !sr[5'h17][6] && h_addr[16:14] == 3'b110) begin
                    is_mmio   = 1'b1;           // B8000h-BBFFFh, aliased every 256
                    mmio_base = h_addr[7:0];
                end else if (gr[6'h31][6] && h_addr[16:14] == 3'b111) begin
                    is_sysap  = 1'b1;           // BC000h-BFFFFh
                end else begin
                    is_vgawin = 1'b1;
                    is_mem    = 1'b1;
                    mem_addr  = vga_window_addr(h_addr[16:0]);
                end
            end
        endcase
    end

    // The VGA window (GR6[3:2]) with the offset registers (GR9/GRA/GRB).
    // Linear byte addressing: the planar modes are not modelled.
    function automatic logic [21:0] vga_window_addr(input logic [16:0] a);
        logic [16:0] xa;
        logic [7:0]  off;
        logic [21:0] base;
        case (gr[6'h06][3:2])
            2'd0:    xa = a;                         // 128K at A0000
            2'd1:    xa = {1'b0, a[15:0]};           // 64K at A0000
            default: xa = {2'b0, a[14:0]};           // 32K at B0000 / B8000
        endcase
        off = (gr[6'h0B][0] && xa[15]) ? gr[6'h0A] : gr[6'h09];
        if (gr[6'h0B][0]) xa[15] = 1'b0;
        if (gr[6'h0B][5]) base = {1'b0, off[6:0], 14'd0};
        else              base = {2'b0, off, 12'd0};
        vga_window_addr = (base + {5'd0, xa}) & VRAM_MASK;
    endfunction

    // The MMIO offsets of Table 9-4 as GR indices; 8'hFF = nothing there.
    function automatic logic [7:0] mmio_gr(input logic [7:0] off);
        case (off)
            8'h00: mmio_gr = 8'h00; 8'h01: mmio_gr = 8'h10; 8'h02: mmio_gr = 8'h12; 8'h03: mmio_gr = 8'h14;
            8'h04: mmio_gr = 8'h01; 8'h05: mmio_gr = 8'h11; 8'h06: mmio_gr = 8'h13; 8'h07: mmio_gr = 8'h15;
            8'h08: mmio_gr = 8'h20; 8'h09: mmio_gr = 8'h21; 8'h0A: mmio_gr = 8'h22; 8'h0B: mmio_gr = 8'h23;
            8'h0C: mmio_gr = 8'h24; 8'h0D: mmio_gr = 8'h25; 8'h0E: mmio_gr = 8'h26; 8'h0F: mmio_gr = 8'h27;
            8'h10: mmio_gr = 8'h28; 8'h11: mmio_gr = 8'h29; 8'h12: mmio_gr = 8'h2A; 8'h13: mmio_gr = 8'h2B;
            8'h14: mmio_gr = 8'h2C; 8'h15: mmio_gr = 8'h2D; 8'h16: mmio_gr = 8'h2E; 8'h17: mmio_gr = 8'h2F;
            8'h18: mmio_gr = 8'h30; 8'h1A: mmio_gr = 8'h32; 8'h1B: mmio_gr = 8'h33;
            8'h1C: mmio_gr = 8'h34; 8'h1D: mmio_gr = 8'h35;
            8'h40: mmio_gr = 8'h31;
            default: mmio_gr = 8'hFF;
        endcase
    endfunction

    // ---- register reads (combinational, no side effects) -------------------

    logic [9:0] lane_port;
    assign lane_port = port_base + {8'd0, lane};

    // the CRTC lives at 3D4/3D5 in colour, 3B4/3B5 in monochrome (MISC[0])
    function automatic logic port_is_crx(input logic [9:0] p);
        port_is_crx = (p == 10'h3D4 && misc[0]) || (p == 10'h3B4 && !misc[0]);
    endfunction
    function automatic logic port_is_crd(input logic [9:0] p);
        port_is_crd = (p == 10'h3D5 && misc[0]) || (p == 10'h3B5 && !misc[0]);
    endfunction
    function automatic logic port_is_stat(input logic [9:0] p);
        port_is_stat = (p == 10'h3DA && misc[0]) || (p == 10'h3BA && !misc[0]);
    endfunction

    function automatic logic [7:0] read_sr(input logic [4:0] i);
        case (i)
            5'h06: read_sr = sr6_key ? 8'h12 : 8'hFF;
            5'h08: read_sr = sr[5'h08][6] ? {ddc_sda_in, sr[5'h08][6:3], ddc_scl_in, sr[5'h08][1:0]}
                                          : sr[5'h08];
            5'h19, 5'h1A: read_sr = 8'h00;          // signature result
            default: read_sr = sr[i];
        endcase
    endfunction

    function automatic logic [7:0] read_gr(input logic [5:0] i);
        case (i)
            6'h16: read_gr = scan_line[7:0];
            6'h17: read_gr = {gr[6'h17][7:2], scan_line[9:8]};
            6'h31: read_gr = {gr[6'h31][7:5], blt_buf_valid, 1'b0, 1'b0, blt_busy, blt_busy};
            default: read_gr = gr[i];
        endcase
    endfunction

    function automatic logic [7:0] read_cr(input logic [5:0] i);
        case (i)
            6'h22: read_cr = 8'h00;                 // data latches: not modelled
            6'h24: read_cr = {ar_ff, 7'd0};
            6'h25: read_cr = 8'h00;                 // part status
            6'h26: read_cr = {3'd0, arx};
            6'h27: read_cr = 8'hB8;                 // CL-GD5446: 101110b in bits 7:2
            default: read_cr = cr[i];
        endcase
    endfunction

    function automatic logic [7:0] dac_component(input logic [17:0] p, input logic [1:0] sub);
        case (sub)
            2'd0:    dac_component = {2'd0, p[17:12]};
            2'd1:    dac_component = {2'd0, p[11:6]};
            default: dac_component = {2'd0, p[5:0]};
        endcase
    endfunction

    logic [17:0] dac_rd_entry;
    assign dac_rd_entry = (sr[5'h12][1] && dac_raddr[3:0] inside {4'h0, 4'h2, 4'hF})
                          ? pal_x[dac_raddr[3:0]] : pal[dac_raddr];

    function automatic logic [7:0] read_port(input logic [9:0] p);
        read_port = 8'hFF;
        if (port_is_crx(p))        read_port = {1'b0, crx};
        else if (port_is_crd(p))   read_port = !crx[6] ? read_cr(crx[5:0]) :
                                               (crx[5:4] == 2'b01) ? crv[crx[3:0]] : 8'h00;
        else if (port_is_stat(p))  read_port = {4'd0, scan_vs, 2'd0, !scan_de};
        else case (p)
            10'h3C0: read_port = {2'd0, ar_disp, arx};
            10'h3C1: read_port = ar[arx];
            10'h3C2: read_port = {vint_flag, 2'd0, 1'b1, 4'd0};   // switch sense reads 1
            10'h3C3: read_port = 8'h01;
            10'h3C4: read_port = {srx == 5'h10 ? cur_x_lo : srx == 5'h11 ? cur_y_lo : 3'd0, srx};
            10'h3C5: read_port = read_sr(srx);
            10'h3C6: read_port = (hdr_cnt == 3'd4) ? hdr : pixmask;
            10'h3C7: read_port = {6'd0, dac_rd, dac_rd};
            10'h3C8: read_port = dac_waddr;
            10'h3C9: read_port = dac_component(dac_rd_entry, dac_sub);
            10'h3CA: read_port = fc;
            10'h3CC: read_port = misc;
            10'h3CE: read_port = {2'd0, grx};
            10'h3CF: read_port = read_gr(grx);
            default: ;
        endcase
    endfunction

    function automatic logic [31:0] read_cfg(input logic [5:0] dw);
        case (dw)
            6'h00: read_cfg = 32'h00B8_1013;
            6'h01: read_cfg = {5'd0, 2'b01, 19'd0, pci_shadow, 3'd0, pci_mem_en, pci_io_en};
            6'h02: read_cfg = {24'h030000, PCI_REV};
            6'h04: read_cfg = {pci_bar0, 25'd0};
            6'h05: read_cfg = {pci_bar1, 12'd0};
            6'h0C: read_cfg = {pci_rom, 13'd0, pci_rom_en};
            6'h0F: read_cfg = {16'd0, 7'd0, INTR_PIN, pci_intline};
            default: read_cfg = 32'h0;
        endcase
    endfunction

    // ---- the sequential side -----------------------------------------------------

    logic [31:0] mem_rd_swapped;
    logic [31:0] mem_word;
    assign mem_word = h_addr[2] ? m_rdata[63:32] : m_rdata[31:0];
    always_comb begin
        for (int k = 0; k < 4; k++)
            mem_rd_swapped[8*k +: 8] = mem_word[8*(k ^ 32'(mem_swap)) +: 8];
    end

    // write side of the memory access: lanes swapped by the aperture, and
    // masked by SR2 as a byte write protect (GRB[2]: eight lanes; 9.4.11.3)
    logic [7:0]  hw_be;
    logic [63:0] hw_data;
    always_comb begin
        hw_be   = '0;
        hw_data = '0;
        for (int k = 0; k < 4; k++) begin
            int lk, b;
            lk = k ^ 32'(mem_swap);                  // memory byte within the dword
            b  = lk + (h_addr[2] ? 4 : 0);           // ...and within the qword
            if (h_be[k]) begin
                hw_be[b] = gr[6'h0B][2] ? sr[2][b] : sr[2][lk];
                hw_data[8*b +: 8] = h_wdata[8*k +: 8];
            end
        end
    end

    assign blt_is_sys = blt_sys_want;

    // one register byte write, with its side effects
    task automatic write_port(input logic [9:0] p, input logic [7:0] d);
        if (port_is_crx(p)) begin
            crx <= d[6:0];
        end else if (port_is_crd(p)) begin
            // CR0-CR7 are write protected by CR11[7], except CR7[4]
            if (crx[6]) begin
                if (crx[5:4] == 2'b01) crv[crx[3:0]] <= d;
            end else if (crx[5:0] <= 6'h06) begin
                if (!cr[6'h11][7]) cr[crx[5:0]] <= d;
            end else if (crx[5:0] == 6'h07) begin
                if (!cr[6'h11][7]) cr[7] <= d;
                else cr[7][4] <= d[4];
            end else begin
                cr[crx[5:0]] <= d;
                if (crx[5:0] == 6'h11 && !d[4]) vint_flag <= 1'b0;
            end
        end else if (port_is_stat(p)) begin
            fc <= d;
        end else case (p)
            10'h3C0: begin
                if (!ar_ff) begin
                    arx     <= d[4:0];
                    ar_disp <= d[5];
                end else begin
                    ar[arx] <= d;
                end
                ar_ff <= !ar_ff;
            end
            10'h3C2: misc <= d;
            10'h3C4: begin
                srx    <= d[4:0];
                srx_hi <= d[7:5];
            end
            10'h3C5: begin
                // SR10/SR11: the index's bits 7:5 are the position's low
                // three bits, taken with the data (TRM 8.7: AX = x << 5 | 10h)
                if (srx == 5'h06) sr6_key <= (d == 8'h12);
                else sr[srx] <= d;
                if (srx == 5'h10) cur_x_lo <= srx_hi;
                if (srx == 5'h11) cur_y_lo <= srx_hi;
            end
            10'h3C6: begin
                if (hdr_cnt == 3'd4) hdr <= d;
                else pixmask <= d;
                hdr_cnt <= 3'd0;
            end
            10'h3C7: begin
                dac_raddr <= d; dac_rd <= 1'b1; dac_sub <= 2'd0; hdr_cnt <= 3'd0;
            end
            10'h3C8: begin
                dac_waddr <= d; dac_rd <= 1'b0; dac_sub <= 2'd0; hdr_cnt <= 3'd0;
            end
            10'h3C9: begin
                hdr_cnt <= 3'd0;
                case (dac_sub)
                    2'd0: begin dac_r <= d[5:0]; dac_sub <= 2'd1; end
                    2'd1: begin dac_g <= d[5:0]; dac_sub <= 2'd2; end
                    default: begin
                        if (sr[5'h12][1] && dac_waddr[3:0] inside {4'h0, 4'h2, 4'hF})
                            pal_x[dac_waddr[3:0]] <= {dac_r, dac_g, d[5:0]};
                        else
                            pal[dac_waddr] <= {dac_r, dac_g, d[5:0]};
                        dac_waddr <= dac_waddr + 8'd1;
                        dac_sub   <= 2'd0;
                    end
                endcase
            end
            10'h3CE: grx <= d[5:0];
            10'h3CF: write_gr(grx, d);
            default: ;
        endcase
    endtask

    task automatic write_gr(input logic [5:0] i, input logic [7:0] d);
        case (i)
            // GR0/GR1 keep all eight bits: they are the BitBLT colours
            // (5.1), which Picasso96 and cirrusfb program with GRB[2] clear.
            // Whether a read gives four bits in VGA mode is unverified.
            6'h31: begin
                // bits 1 and 2 are commands; 7, 6, 5 are modes
                gr[6'h31][7:5] <= d[7:5];
                if (d[2]) blt_reset <= 1'b1;
                else if (d[1]) blt_start <= 1'b1;
            end
            6'h33: if (gr[6'h31][7] || gr[6'h0E][5]) gr[6'h33] <= d;
            6'h2A: begin
                gr[i] <= d;
                if (gr[6'h31][7]) blt_buf_valid <= 1'b1;   // the parameter set is complete
            end
            6'h16: ;                                   // read only
            6'h17: gr[6'h17] <= {d[7:2], 2'd0};
            default: gr[i] <= d;
        endcase
    endtask

    task automatic write_cfg(input logic [5:0] dw);
        case (dw)
            6'h01: if (h_be[0]) begin pci_io_en <= h_wdata[0]; pci_mem_en <= h_wdata[1]; pci_shadow <= h_wdata[5]; end
            6'h04: if (h_be[3]) pci_bar0 <= h_wdata[31:25];
            6'h05: begin
                if (h_be[1]) pci_bar1[3:0]  <= h_wdata[15:12];
                if (h_be[2]) pci_bar1[11:4] <= h_wdata[23:16];
                if (h_be[3]) pci_bar1[19:12] <= h_wdata[31:24];
            end
            6'h0C: begin
                if (h_be[0]) pci_rom_en <= h_wdata[0];
                if (h_be[1]) pci_rom[1:0] <= h_wdata[15:14];
                if (h_be[2]) pci_rom[9:2] <= h_wdata[23:16];
                if (h_be[3]) pci_rom[17:10] <= h_wdata[31:24];
            end
            6'h0F: if (h_be[0]) pci_intline <= h_wdata[7:0];
            default: ;
        endcase
    endtask

    // the BitBLT registers are refused while a buffered set waits (9.4.3.3)
    logic lane_is_blt_reg;
    always_comb begin
        logic [5:0] gi;
        gi = is_mmio ? mmio_gr(mmio_base + {6'd0, lane})[5:0] : grx;
        lane_is_blt_reg = h_we && blt_buf_valid && blt_busy &&
                          ((is_mmio && mmio_gr(mmio_base + {6'd0, lane}) != 8'hFF && gi != 6'h31) ||
                           (is_io && lane_port == 10'h3CF && gi >= 6'h20 && gi <= 6'h35 && gi != 6'h31));
    end

    always_ff @(posedge clk) begin
        blt_start <= 1'b0;
        blt_reset <= 1'b0;
        blt_sys_wr <= 1'b0;

        if (rst) begin
            hst <= H_IDLE;
            h_ack <= 1'b0;
            hr_req <= 1'b0;
            hr_we <= 1'b0;
            lane <= 2'd0;
            rd <= '0;
            for (int i = 0; i < 32; i++) sr[i] <= 8'h00;
            for (int i = 0; i < 64; i++) begin gr[i] <= 8'h00; cr[i] <= 8'h00; end
            for (int i = 0; i < 32; i++) ar[i] <= 8'h00;
            // VCLK reset values, TRM 8.5
            sr[5'h0B] <= 8'h66; sr[5'h1B] <= 8'h3B;
            sr[5'h0C] <= 8'h5B; sr[5'h1C] <= 8'h2F;
            sr[5'h0D] <= 8'h45; sr[5'h1D] <= 8'h30;
            sr[5'h0E] <= 8'h7E; sr[5'h1E] <= 8'h33;
            sr[5'h0F] <= 8'h18;                 // 64-bit DRAM bus (SRF[4:3] = 11)
            gr[6'h0C] <= 8'hFF;                 // colour key compare
            misc <= 8'h00; fc <= 8'h00; hdr <= 8'h00; pixmask <= 8'hFF;
            srx <= 5'd0; grx <= 6'd0; crx <= 7'd0; arx <= 5'd0;
            for (int i = 0; i < 16; i++) crv[i] <= 8'h00;
            ar_ff <= 1'b0; ar_disp <= 1'b0; hdr_cnt <= 3'd0;
            cur_x_lo <= 3'd0; cur_y_lo <= 3'd0; srx_hi <= 3'd0; sr6_key <= 1'b0;
            dac_waddr <= 8'h00; dac_raddr <= 8'h00; dac_sub <= 2'd0; dac_rd <= 1'b0;
            dac_r <= 6'd0; dac_g <= 6'd0;
            pci_mem_en <= 1'b0; pci_io_en <= 1'b0; pci_shadow <= 1'b0;
            pci_bar0 <= 7'd0; pci_bar1 <= 20'd0; pci_rom <= 18'd0; pci_rom_en <= 1'b0;
            pci_intline <= 8'h00;
            vint_flag <= 1'b0;
            blt_buf_valid <= 1'b0;
        end else begin
            h_ack <= 1'b0;

            // the vertical retrace interrupt (TRM 4.38, CR11): bit 4 = 0
            // clears the pending bit and holds it clear, 1 lets the next
            // vertical sync set it; bit 5 = 1 disables the interrupt.
            // Table 9-44 (p.9-61) has the two bits the other way round;
            // the register page, the VGA standard and Picasso96 agree on
            // this one (doc/gd5446.md)
            if (!cr[6'h11][4]) vint_flag <= 1'b0;
            else if (scan_vs_start && !cr[6'h11][5]) vint_flag <= 1'b1;

            // the blitter takes the buffered set when it starts; with
            // autostart (GR31[7]) a complete set starts itself as soon as
            // the engine is idle (9.4.3.2)
            if (blt_start) blt_buf_valid <= 1'b0;
            if (gr[6'h31][7] && blt_buf_valid && !blt_busy && !blt_start) blt_start <= 1'b1;

            // any access to the DAC other than 3C6 resets the HDR counter
            // (done in write_port / the read side below)

            case (hst)
            H_IDLE: begin
                if (h_req && !h_ack) begin
                    lane <= 2'd0;
                    rd   <= 32'h0;
                    if (is_cfg) begin
                        if (h_we) write_cfg(h_addr[7:2]);
                        else rd <= read_cfg(h_addr[7:2]);
                        hst <= H_ACK;
                    end else if (is_sysap) begin
                        hst <= H_SYS;
                    end else if (is_mem) begin
                        // a write to the frame buffer while a system-to-screen
                        // BitBLT wants data goes to the engine instead (9.4.5),
                        // unless GR31[6] gives it its own aperture or GR31[5]
                        // pauses it
                        if (h_we && blt_is_sys && !gr[6'h31][6] && !gr[6'h31][5]) begin
                            hst <= H_SYS;
                        end else begin
                            hr_req   <= 1'b1;
                            hr_we    <= h_we;
                            hr_addr  <= mem_addr[21:3];
                            hr_be    <= hw_be;
                            hr_wdata <= hw_data;
                            hst      <= H_MEM;
                        end
                    end else begin
                        hst <= H_LANE;
                    end
                end
            end

            H_LANE: begin
                // one byte lane per clock, in address order
                if (lane_is_blt_reg) begin
                    // retry: hold the access until the engine takes the set
                end else begin
                    if (h_be[lane]) begin
                        if (is_mmio) begin
                            logic [7:0] gi;
                            gi = mmio_gr(mmio_base + {6'd0, lane});
                            if (gi != 8'hFF) begin
                                if (h_we) write_gr(gi[5:0], h_wdata[8*lane +: 8]);
                                else if (gi == 8'h31) rd[8*lane +: 8] <= read_gr(6'h31);
                            end
                        end else if (is_io) begin
                            if (h_we) write_port(lane_port, h_wdata[8*lane +: 8]);
                            else begin
                                rd[8*lane +: 8] <= read_port(lane_port);
                                // read side effects
                                if (port_is_stat(lane_port)) ar_ff <= 1'b0;
                                if (lane_port == 10'h3C6) hdr_cnt <= (hdr_cnt == 3'd4) ? 3'd0 : hdr_cnt + 3'd1;
                                else if (lane_port inside {10'h3C7, 10'h3C8, 10'h3C9}) hdr_cnt <= 3'd0;
                                if (lane_port == 10'h3C9) begin
                                    if (dac_sub == 2'd2) begin
                                        dac_raddr <= dac_raddr + 8'd1;
                                        dac_sub   <= 2'd0;
                                    end else dac_sub <= dac_sub + 2'd1;
                                end
                            end
                        end
                    end
                    if (lane == 2'd3) hst <= H_ACK;
                    lane <= lane + 2'd1;
                end
            end

            H_MEM: begin
                if (hr_ack) begin
                    hr_req <= 1'b0;
                    if (!h_we) rd <= mem_rd_swapped;
                    hst <= H_ACK;
                end
            end

            H_SYS: begin
                // system-to-screen data: taken when the engine is ready for
                // it, discarded when no BitBLT wants any (GR31[6] text)
                if (!h_we) begin
                    rd  <= 32'h0;
                    hst <= H_ACK;
                end else if (!blt_is_sys || gr[6'h31][5]) begin
                    hst <= H_ACK;
                end else if (blt_sys_rdy) begin
                    blt_sys_wr <= 1'b1;
                    hst <= H_ACK;
                end
            end

            H_ACK: begin
                h_ack   <= 1'b1;
                h_rdata <= rd;
                hst     <= H_IDLE;
            end

            default: hst <= H_IDLE;
            endcase
        end
    end

    // ---- working copy for the blitter ------------------------------------
    //
    // The parameter registers are buffered: the engine runs from the copy
    // taken when it starts, so the host can load the next set meanwhile
    // (9.4.3.2). Without autostart the copy is taken on the start bit.
    always_ff @(posedge clk) begin
        if (rst) begin
            for (int i = 0; i < 64; i++) gr_w[i] <= 8'h00;
        end else if (blt_start) begin
            for (int i = 0; i < 64; i++) gr_w[i] <= gr[i];
        end
    end

    logic _unused;
    assign _unused = &{1'b0, blt_done, is_vgawin, h_addr[1:0], mem_addr[2:0]};

endmodule
