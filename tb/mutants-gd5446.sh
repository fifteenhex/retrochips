#!/usr/bin/env bash
# mutants-gd5446.sh - put CL-GD5446 defects back; tb_gd5446 must fail on each.
#
# The defects a model of this chip is known to grow: a ROP table entry
# wrong, the reverse direction ignored, a width or height one out, a
# pitch applied to the wrong side, expansion bits taken LSB first or
# advanced per byte instead of per pixel, the pattern row offset lost,
# transparency or clipping forgotten, the 16-bit key compared by one
# byte, host data taken LSB first, byte granularity lost at a line's end,
# the sense bit ignored, the lane mask ignored, the pattern stride wrong;
# the CRTC's +5/+2, the start address and offset units, the extension
# bits dropped, the pixel formats' byte orders, the clock-doubled mode
# lost, the cursor planes swapped or misplaced, the row repeat and split
# screen gone, the screen-off bit ignored, the start skip lost; the
# apertures, the HDR count, the key, the ID, the CRTC write protect, the
# DAC increment, the extended LUT, the MMIO map, the GR33 protect,
# autostart, the BARs, the interrupt gate. Each is a one-line edit.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=gd5446
MUT_TB=tb/tb_gd5446.cpp
MUT_SRC="gd5446/gd5446_blt.sv gd5446/gd5446_scan.sv gd5446/gd5446.sv"
MUT_INC="gd5446"
B=gd5446/gd5446_blt.sv
S=gd5446/gd5446_scan.sv
T=gd5446/gd5446.sv
mut_init

# ---- the BitBLT engine ----
mutate "ROP 59h (XOR) table entry wrong" $B '
s = s.replace("8\x27h59: rop_f = 4\x27b0110;", "8\x27h59: rop_f = 4\x27b0111;")'
mutate "ROP: the NOT S AND NOT D term dropped" $B '
s = s.replace(" | (~s & ~d & {8{f[0]}});", ";")'
mutate "reverse direction ignored" $B '
s = s.replace("p_rev     <= mode[0] && !mode[7] && !mode[6] && !mode[3] && !mode[2];", "p_rev     <= 1\x27b0;")'
mutate "a line one byte too long" $B '
s = s.replace("assign line_done_after = (x == width);", "assign line_done_after = (x == width + 13\x27d1);")'
mutate "the source pitch added to the destination" $B '
s = s.replace("dst_line <= dst_line + 22\x27(dpitch);", "dst_line <= dst_line + 22\x27(spitch);")'
mutate "expansion bits taken LSB first" $B '
s = s.replace("ebit_v = sbyte[~ebit[2:0]];", "ebit_v = sbyte[ebit[2:0]];")'
mutate "expansion bit advanced with the first byte of a pixel" $B '
s = s.replace("if (bip == p_bpp - 3\x27d1) ebit <= ebit + 25\x27d1;", "if (bip == 3\x27d0) ebit <= ebit + 25\x27d1;")'
mutate "pattern row offset GR2C[2:0] lost" $B '
s = s.replace("pat_row = src[2:0] + y[2:0];", "pat_row = y[2:0];")'
mutate "expanded background written despite transparency" $B '
s = s.replace("if (p_expand || p_solid) skip_now = is_bg;", "if (p_expand || p_solid) skip_now = 1\x27b0;")'
mutate "16-bit transparency compares one byte" $B '
s = s.replace("({sbyte2, sbyte} == transp)", "(sbyte == transp[7:0])")'
mutate "left clip one pixel too many" $B '
s = s.replace("clipped = (p_expand || p_pattern) && pix < 13\x27(p_clip[2:0]);", "clipped = (p_expand || p_pattern) && pix <= 13\x27(p_clip[2:0]);")'
mutate "GR33[3] background-only clipping ignored" $B '
s = s.replace("if (p_bgclip) clipped = clipped && is_bg && p_expand;", "if (p_bgclip) clipped = clipped;")'
mutate "solid fill reads a pattern instead" $B '
s = s.replace("p_solid   <= modeext[2] && mode[7] && mode[6];", "p_solid   <= 1\x27b0;")'
mutate "SR2 lane mask ignored by the engine" $B '
s = s.replace("write_lane = !clipped && !skip_now && lane_mask[lane];", "write_lane = !clipped && !skip_now;")'
mutate "host expansion data taken LSB first" $B '
s = s.replace("ebit_v = sysd[{sysbits[4:3], ~sysbits[2:0]}];", "ebit_v = sysd[sysbits[4:0]];")'
mutate "byte granularity lost at a line end" $B '
s = s.replace("if (p_expand && !p_dword) sysbits <= {sysbits[5:3] + 3\x27(|sysbits[2:0]), 3\x27d0};", "if (1\x27b0) sysbits <= 6\x27d0;")'
mutate "GR33[1] inverted sense ignored" $B '
s = s.replace("bit_eff  = ebit_v ^ (p_inv && p_sys && p_transp);", "bit_eff  = ebit_v;")'
mutate "height one line short" $B '
s = s.replace("if (y == height) begin", "if (y == height - 11\x27d1 || height == 11\x27d0) begin")'
mutate "16-bpp pattern stride of 8 bytes" $B '
s = s.replace("3\x27d2:    begin pat_stride = 6\x27d16; pat_base = {src[21:7], 7\x27d0}; end", "3\x27d2:    begin pat_stride = 6\x27d8; pat_base = {src[21:7], 7\x27d0}; end")'
mutate "a line ends when eight bits of x pass the width" $B '
s = s.replace("if (x == 13\x27d0 || x > width) st <= S_LINE_END;", "if (x == 13\x27d0 || x[7:0] > width[7:0]) st <= S_LINE_END;")'
mutate "host colour data not discarded to the dword" $B '
s = s.replace("else sysbits <= 6\x27d32;", "else sysbits <= sysbits;")'

# ---- the display ----
mutate "horizontal total CR0 + 4" $S '
s = s.replace("h_total       = cr[6\x27h00] + 8\x27d5;", "h_total       = cr[6\x27h00] + 8\x27d4;")'
mutate "vertical total CR6 + 1" $S '
s = s.replace("v_total       = {cr[6\x27h07][5], cr[6\x27h07][0], cr[6\x27h06]} + 10\x27d2;", "v_total       = {cr[6\x27h07][5], cr[6\x27h07][0], cr[6\x27h06]} + 10\x27d1;")'
mutate "start address in words, not dwords" $S '
s = s.replace("start_bytes   = {start_addr, 2\x27d0};", "start_bytes   = {1\x27b0, start_addr, 1\x27b0};")'
mutate "offset in units of four bytes" $S '
s = s.replace("pitch_bytes   = {10\x27d0, offset, 3\x27d0};", "pitch_bytes   = {11\x27d0, offset, 2\x27d0};")'
mutate "offset bit 8 (CR1B[4]) dropped" $S '
s = s.replace("offset        = {cr[6\x27h1B][4], cr[6\x27h13]};", "offset        = {1\x27b0, cr[6\x27h13]};")'
mutate "start address bit 19 (CR1D[7]) dropped" $S '
s = s.replace("start_addr    = {cr[6\x27h1D][7], cr[6\x27h1B][3:2], cr[6\x27h1B][0], cr[6\x27h0C], cr[6\x27h0D]};", "start_addr    = {1\x27b0, cr[6\x27h1B][3:2], cr[6\x27h1B][0], cr[6\x27h0C], cr[6\x27h0D]};")'
mutate "5:6:5 green replicate bits wrong" $S '
s = s.replace("pix_word[10:5], pix_word[10:9],", "pix_word[10:5], pix_word[6:5],")'
mutate "24-bpp bytes read R G B" $S '
s = s.replace("pix_direct <= {pix_word[23:16], pix_word[15:8], pix_word[7:0]};", "pix_direct <= {pix_word[7:0], pix_word[15:8], pix_word[23:16]};")'
mutate "256-colour mix keyed on bit 14" $S '
s = s.replace("end else if (hdr[4] && pix_word[15]) begin", "end else if (hdr[4] && pix_word[14]) begin")'
mutate "clock-doubled 8 bpp not recognised" $S '
s = s.replace("mux8 = ext_mode && path == 3\x27b011 && pal_mode;", "mux8 = 1\x27b0;")'
mutate "cursor planes swapped" $S '
s = s.replace("cur_sel <= {cur_p1[6\x27d63 - cx[5:0]], cur_p0[6\x27d63 - cx[5:0]]};", "cur_sel <= {cur_p0[6\x27d63 - cx[5:0]], cur_p1[6\x27d63 - cx[5:0]]};")'
mutate "32 x 32 cursor plane 1 at +64" $S '
s = s.replace("cur_addr1 = cur_addr0 + 22\x27d128;", "cur_addr1 = cur_addr0 + 22\x27d64;")'
mutate "64 x 64 cursor rows of eight bytes" $S '
s = s.replace("cur_addr0 = cur_base + {12\x27d0, cur_row[5:0], 4\x27d0};", "cur_addr0 = cur_base + {13\x27d0, cur_row[5:0], 3\x27d0};")'
mutate "cursor one pixel too narrow" $S '
s = s.replace("11\x27(px) >= cur_x && cx < (cur_big ? 11\x27d64 : 11\x27d32)) begin", "11\x27(px) >= cur_x && cx < (cur_big ? 11\x27d63 : 11\x27d31)) begin")'
mutate "row repeat (CR9) never counts" $S '
s = s.replace("if (rs == cr[6\x27h09][4:0]) rs <= 5\x27d0;\n                            else rs <= rs + 5\x27d1;", "rs <= 5\x27d0;")'
mutate "line compare ignored" $S '
s = s.replace("else if (vc == line_cmp && rs_last) next_base = 22\x27d0;", "")'
mutate "SR1[5] screen off ignored" $S '
s = s.replace("assign screen_off = sr[5\x27h01][5];", "assign screen_off = 1\x27b0;")'
mutate "a start address inside a qword not skipped" $S '
s = s.replace("skip_left <= next_base[2:0];", "skip_left <= 3\x27d0;")'

# ---- the host side ----
mutate "aperture 1 swaps within dwords" $T '
s = s.replace("2\x27d1:    mem_swap = 2\x27d1;", "2\x27d1:    mem_swap = 2\x27d3;")'
mutate "the HDR after three reads" $T '
s = s.replace("hdr_cnt <= (hdr_cnt == 3\x27d4) ? 3\x27d0 : hdr_cnt + 3\x27d1;", "hdr_cnt <= (hdr_cnt == 3\x27d4) ? 3\x27d0 : (hdr_cnt == 3\x27d3 ? 3\x27d4 : hdr_cnt + 3\x27d2);")'
mutate "SR6 key is 21h" $T '
s = s.replace("sr6_key <= (d == 8\x27h12);", "sr6_key <= (d == 8\x27h21);")'
mutate "CR27 reads A8h" $T '
s = s.replace("6\x27h27: read_cr = 8\x27hB8;", "6\x27h27: read_cr = 8\x27hA8;")'
mutate "CR11[7] does not protect CR0-CR6" $T '
s = s.replace("if (!cr[6\x27h11][7]) cr[crx[5:0]] <= d;", "cr[crx[5:0]] <= d;")'
mutate "palette write address does not increment" $T '
s = s.replace("dac_waddr <= dac_waddr + 8\x27d1;", "dac_waddr <= dac_waddr;")'
mutate "SR12[1] extended LUT entries not writable" $T '
s = s.replace("if (sr[5\x27h12][1] && dac_waddr[3:0] inside {4\x27h0, 4\x27h2, 4\x27hF})\n                            pal_x", "if (1\x27b0)\n                            pal_x")'
mutate "MMIO offset 10h is the source address" $T '
s = s.replace("8\x27h10: mmio_gr = 8\x27h28;", "8\x27h10: mmio_gr = 8\x27h2C;")'
mutate "GR33 never write protected" $T '
s = s.replace("6\x27h33: if (gr[6\x27h31][7] || gr[6\x27h0E][5]) gr[6\x27h33] <= d;", "6\x27h33: gr[6\x27h33] <= d;")'
mutate "autostart never starts" $T '
s = s.replace("if (gr[6\x27h31][7] && blt_buf_valid && !blt_busy && !blt_start) blt_start <= 1\x27b1;", "")'
mutate "BAR0 keeps bits 30:24" $T '
s = s.replace("6\x27h04: if (h_be[3]) pci_bar0 <= h_wdata[31:25];", "6\x27h04: if (h_be[3]) pci_bar0 <= h_wdata[30:24];")'
mutate "PCI device ID one off" $T '
s = s.replace("6\x27h00: read_cfg = 32\x27h00B8_1013;", "6\x27h00: read_cfg = 32\x27h00B8_1014;")'
mutate "CRTC index six bits wide (CR57 lands on CR17)" $T '
s = s.replace("crx <= d[6:0];", "crx <= {1\x27b0, d[5:0]};")'
mutate "CR50-CR5F not stored" $T '
s = s.replace("if (crx[5:4] == 2\x27b01) crv[crx[3:0]] <= d;", "if (1\x27b0) crv[crx[3:0]] <= d;")'
mutate "CRX reads back six bits" $T '
s = s.replace("read_port = {1\x27b0, crx};", "read_port = {2\x27b0, crx[5:0]};")'
mutate "INTR# without GR17[2]" $T '
s = s.replace("intr_pull = INTR_PIN && gr[6\x27h17][2] && !cr[6\x27h11][5] && vint_flag;", "intr_pull = INTR_PIN && !cr[6\x27h11][5] && vint_flag;")'
mutate "vertical interrupt regardless of CR11[5]" $T '
s = s.replace("else if (scan_vs_start && !cr[6\x27h11][5]) vint_flag <= 1\x27b1;", "else if (scan_vs_start) vint_flag <= 1\x27b1;")'
mutate "CR11[4] = 0 not held: only the write clears" $T '
s = s.replace("if (!cr[6\x27h11][4]) vint_flag <= 1\x27b0;\n            else if", "if (1\x27b0) vint_flag <= 1\x27b0;\n            else if")'
mutate "the clear on CR11[5] (Table 9-44) instead of CR11[4]" $T '
s = s.replace("if (crx[5:0] == 6\x27h11 && !d[4]) vint_flag <= 1\x27b0;", "if (crx[5:0] == 6\x27h11 && !d[5]) vint_flag <= 1\x27b0;")'
mutate "CR11[5] does not gate INTR#" $T '
s = s.replace("&& !cr[6\x27h11][5] && vint_flag;", "&& vint_flag;")'
mutate "SR2 lane by dword position even with GRB[2]" $T '
s = s.replace("hw_be[b] = gr[6\x27h0B][2] ? sr[2][b] : sr[2][lk];", "hw_be[b] = sr[2][lk];")'
mutate "no second window for system-to-screen data" $T '
s = s.replace("if (h_addr[24]) begin\n                    is_sysap = 1\x27b1;", "if (1\x27b0) begin\n                    is_sysap = 1\x27b1;")'
mutate "offset register 1 never selected" $T '
s = s.replace("off = (gr[6\x27h0B][0] && xa[15]) ? gr[6\x27h0A] : gr[6\x27h09];", "off = gr[6\x27h09];")'
mutate "MMIO block of 512 bytes at the top of memory" $T '
s = s.replace("(h_addr[21:0] & VRAM_MASK) >= (VRAM_MASK - 22\x27d255)) begin", "(h_addr[21:0] & VRAM_MASK) >= (VRAM_MASK - 22\x27d511)) begin")'

mutate "scan_hold does not stop the display fetch" $T '
s = s.replace("if (sr_req && !scan_hold) begin", "if (sr_req) begin")'
mutate "the mirror shows cursor Y as X" $T '
s = s.replace("assign mir_cur_x   = {sr[5\x27h10], cur_x_lo};", "assign mir_cur_x   = {sr[5\x27h11], cur_y_lo};")'
mutate "the mirror palette port reads entry 0" $T '
s = s.replace("pal[mir_pal_a[7:0]];", "pal[0];")'
mutate "the CR5x mirror shows CR50 where CR51 is" $T '
s = s.replace("mir_crv[8*i +: 8] = crv[i];", "mir_crv[8*i +: 8] = crv[i & 14];")'
mutate "the CR5x mirror is zero" $T '
s = s.replace("mir_crv[8*i +: 8] = crv[i];", "mir_crv[8*i +: 8] = 8\x27d0;")'
mutate "the mirror shows AR as zeros" $T '
s = s.replace("assign mir_ar      = ar_flat[255:0];", "assign mir_ar      = 256\x27d0;")'

mut_done
