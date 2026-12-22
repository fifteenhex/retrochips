// i8042_xlat.sv - the 8042's scan-code translation: what the keyboard
// sends in scan-code set 2, as the system sees it in set 1, when bit 6
// of the controller command byte is set.
//
// THE TABLE IS EXTRACTED, NOT TYPED. Each item below is a row of Figure 1,
// "Keyboard Controller Translation", in IBM's PS/2 Hardware Interface
// Technical Reference, Common Interfaces (84F9735), Keyboard/Auxiliary
// Device Controller section, page 5, as printed by
//
//     tools/tables/i8042_xlat.sh --sv
//
// (tools/hex_table.py over the page's text layer, with fourteen cells
// read from the rendered page where the OCR took a D for a 0; the script
// lists them). It covers inputs 00..84. The testbench checks the table
// against a SECOND document, the PC AT Technical Reference's own
// scan-code tables (key by key, and its reserved-code table), which is
// how a misread cell would be found.
//
// Inputs the figure gives no output for:
//   78        the figure prints a dash. The AT Technical Reference's
//             reserved-code table (System Board p. 1-47) gives 57, and
//             that is used.
//   80..82    a dash in the figure and absent from the AT tables. Passed
//             through unchanged: UNVERIFIED.
//   85..FF    not in either table (F0 is the break prefix, handled in
//             i8042.sv). Passed through unchanged: UNVERIFIED, but a
//             keyboard's responses (FA acknowledge, AA self-test passed,
//             EE echo, FE resend) and the E0/E1 prefixes are all in this
//             range, and the PS/2 reference's note on bit 6 says the
//             controller translates them, so they must come through as
//             something; unchanged is what makes a keyboard usable.
//
// `known` is 1 for an input the documents give an output for.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module i8042_xlat (
    input  var logic [7:0] i,
    output var logic [7:0] o,
    output var logic       known
);
    always_comb begin
        known = 1'b1;
        unique case (i)
            8'h00: o = 8'hFF;  8'h01: o = 8'h43;  8'h02: o = 8'h41;  8'h03: o = 8'h3F;
            8'h04: o = 8'h3D;  8'h05: o = 8'h3B;  8'h06: o = 8'h3C;  8'h07: o = 8'h58;
            8'h08: o = 8'h64;  8'h09: o = 8'h44;  8'h0A: o = 8'h42;  8'h0B: o = 8'h40;
            8'h0C: o = 8'h3E;  8'h0D: o = 8'h0F;  8'h0E: o = 8'h29;  8'h0F: o = 8'h59;
            8'h10: o = 8'h65;  8'h11: o = 8'h38;  8'h12: o = 8'h2A;  8'h13: o = 8'h70;
            8'h14: o = 8'h1D;  8'h15: o = 8'h10;  8'h16: o = 8'h02;  8'h17: o = 8'h5A;
            8'h18: o = 8'h66;  8'h19: o = 8'h71;  8'h1A: o = 8'h2C;  8'h1B: o = 8'h1F;
            8'h1C: o = 8'h1E;  8'h1D: o = 8'h11;  8'h1E: o = 8'h03;  8'h1F: o = 8'h5B;
            8'h20: o = 8'h67;  8'h21: o = 8'h2E;  8'h22: o = 8'h2D;  8'h23: o = 8'h20;
            8'h24: o = 8'h12;  8'h25: o = 8'h05;  8'h26: o = 8'h04;  8'h27: o = 8'h5C;
            8'h28: o = 8'h68;  8'h29: o = 8'h39;  8'h2A: o = 8'h2F;  8'h2B: o = 8'h21;
            8'h2C: o = 8'h14;  8'h2D: o = 8'h13;  8'h2E: o = 8'h06;  8'h2F: o = 8'h5D;
            8'h30: o = 8'h69;  8'h31: o = 8'h31;  8'h32: o = 8'h30;  8'h33: o = 8'h23;
            8'h34: o = 8'h22;  8'h35: o = 8'h15;  8'h36: o = 8'h07;  8'h37: o = 8'h5E;
            8'h38: o = 8'h6A;  8'h39: o = 8'h72;  8'h3A: o = 8'h32;  8'h3B: o = 8'h24;
            8'h3C: o = 8'h16;  8'h3D: o = 8'h08;  8'h3E: o = 8'h09;  8'h3F: o = 8'h5F;
            8'h40: o = 8'h6B;  8'h41: o = 8'h33;  8'h42: o = 8'h25;  8'h43: o = 8'h17;
            8'h44: o = 8'h18;  8'h45: o = 8'h0B;  8'h46: o = 8'h0A;  8'h47: o = 8'h60;
            8'h48: o = 8'h6C;  8'h49: o = 8'h34;  8'h4A: o = 8'h35;  8'h4B: o = 8'h26;
            8'h4C: o = 8'h27;  8'h4D: o = 8'h19;  8'h4E: o = 8'h0C;  8'h4F: o = 8'h61;
            8'h50: o = 8'h6D;  8'h51: o = 8'h73;  8'h52: o = 8'h28;  8'h53: o = 8'h74;
            8'h54: o = 8'h1A;  8'h55: o = 8'h0D;  8'h56: o = 8'h62;  8'h57: o = 8'h6E;
            8'h58: o = 8'h3A;  8'h59: o = 8'h36;  8'h5A: o = 8'h1C;  8'h5B: o = 8'h1B;
            8'h5C: o = 8'h75;  8'h5D: o = 8'h2B;  8'h5E: o = 8'h63;  8'h5F: o = 8'h76;
            8'h60: o = 8'h55;  8'h61: o = 8'h56;  8'h62: o = 8'h77;  8'h63: o = 8'h78;
            8'h64: o = 8'h79;  8'h65: o = 8'h7A;  8'h66: o = 8'h0E;  8'h67: o = 8'h7B;
            8'h68: o = 8'h7C;  8'h69: o = 8'h4F;  8'h6A: o = 8'h7D;  8'h6B: o = 8'h4B;
            8'h6C: o = 8'h47;  8'h6D: o = 8'h7E;  8'h6E: o = 8'h7F;  8'h6F: o = 8'h6F;
            8'h70: o = 8'h52;  8'h71: o = 8'h53;  8'h72: o = 8'h50;  8'h73: o = 8'h4C;
            8'h74: o = 8'h4D;  8'h75: o = 8'h48;  8'h76: o = 8'h01;  8'h77: o = 8'h45;
            8'h79: o = 8'h4E;  8'h7A: o = 8'h51;  8'h7B: o = 8'h4A;  8'h7C: o = 8'h37;
            8'h7D: o = 8'h49;  8'h7E: o = 8'h46;  8'h7F: o = 8'h54;  8'h83: o = 8'h41;
            8'h84: o = 8'h54;
            // AT Technical Reference, System Board p. 1-47 (the PS/2
            // figure prints a dash here)
            8'h78: o = 8'h57;
            default: begin
                o     = i;
                known = 1'b0;
            end
        endcase
    end
endmodule

`default_nettype wire
