// i82596_pkg.sv - shared definitions of the 82596 model: how a memory
// entity sits on the 32-bit data bus, and the Ethernet CRC.
//
// THE MEMORY PORT IS THE CHIP'S DATA BUS: a dword-aligned address and
// four byte lanes, lane i = D(8i+7:8i), enabled by BE(i) (data sheet
// 290219-006 p. 10, "BE0 indicates D0-D7 ..."). Which byte of memory is
// on which lane is the LE/BE pin's business (p. 12): little endian puts
// the byte at address 4n+k on lane k, big endian on lane 3-k.
//
// The data sheet's structures are drawn as an EVEN WORD (bits 15-0) and
// an ODD WORD (bits 31-16) of a dword (p. 25 and every figure after).
// Read with big endian ordering, those are two 16-bit big endian words,
// the even one at the lower address -- what pp. 28-29 call the A1
// stepping's definition, and what the C step keeps for "the SCB absolute
// address and statistical counters". SYSBUS bit 7 makes the C step read
// a 32-bit ADDRESS POINTER as one big endian dword instead (p. 29 and
// figure 15). So there are three kinds of entity:
//
//   byte   a byte at its own address               (frame data, IA, config)
//   word   16 bits at an even address              (status, command, counts)
//   w2     two words, low word at the lower address (counters, SCB address)
//   ptr    a w2, or with SYSBUS bit 7 in big endian a true dword
//
// In little endian all three dword views are the dword on the bus.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

package i82596_pkg;

    // ---- entities on the bus ------------------------------------------

    // lane carrying the byte at address offset `a` within its dword
    function automatic logic [1:0] lane(input logic le, input logic [1:0] a);
        lane = le ? a : ~a;
    endfunction

    function automatic logic [7:0] get_byte(input logic le, input logic [31:0] d,
                                            input logic [1:0] a);
        logic [1:0] l;
        l = lane(le, a);
        get_byte = d[8*l +: 8];
    endfunction

    // the word at an even address; a1 = address bit 1
    function automatic logic [15:0] get_word(input logic le, input logic [31:0] d,
                                             input logic a1);
        get_word = (le ^ a1) ? d[15:0] : d[31:16];
    endfunction

    function automatic logic [31:0] get_w2(input logic le, input logic [31:0] d);
        get_w2 = le ? d : {d[15:0], d[31:16]};
    endfunction

    function automatic logic [31:0] get_ptr(input logic le, input logic be32,
                                            input logic [31:0] d);
        get_ptr = (le || be32) ? d : {d[15:0], d[31:16]};
    endfunction

    // the lanes and bus data that write one byte / one word / a w2
    function automatic logic [3:0] be_byte(input logic le, input logic [1:0] a);
        be_byte = 4'b0001 << lane(le, a);
    endfunction

    function automatic logic [3:0] be_word(input logic le, input logic a1);
        be_word = (le ^ a1) ? 4'b0011 : 4'b1100;
    endfunction

    function automatic logic [31:0] put_w2(input logic le, input logic [31:0] v);
        put_w2 = le ? v : {v[15:0], v[31:16]};
    endfunction

    function automatic logic [31:0] put_ptr(input logic le, input logic be32,
                                            input logic [31:0] v);
        put_ptr = (le || be32) ? v : {v[15:0], v[31:16]};
    endfunction

    // ---- segmented addresses (pp. 15, 28; table 1) -----------------------
    //
    // In the 82586 and 32-bit Segmented modes every command block, frame
    // and buffer descriptor and the SCB is addressed as the SCB's base
    // (from the ISCP) plus a 16-bit offset; the 82586 mode's addresses are
    // 24 bits (A31-A24 are zero). A structure that runs past the segment
    // "will fetch the next contiguous location" (p. 28), so the sum is a
    // plain add, not a 16-bit wrap. The offset of an address, for the
    // pointers the chip writes back, is the low 16 bits of the difference.
    function automatic logic [31:0] seg_addr(input logic m86, input logic [31:0] base,
                                             input logic [15:0] off);
        logic [31:0] s;
        s = base + {16'h0000, off};
        seg_addr = m86 ? {8'h00, s[23:0]} : s;
    endfunction

    // a 16-bit "pointer" of all ones is the list terminator of the
    // segmented structures (TBD, RBD pointers: p. 45, p. 57)
    function automatic logic [31:0] seg_ptr(input logic m86, input logic [31:0] base,
                                            input logic [15:0] off);
        seg_ptr = (off == 16'hFFFF) ? 32'hFFFFFFFF : seg_addr(m86, base, off);
    endfunction

    // ---- the IEEE 802.3 CRC -------------------------------------------
    //
    // Bit-serial, least significant bit of each byte first, as the bits
    // go on the wire (p. 20: the 82596 "computes and appends the CRC").
    // The register starts at all ones; the frame check sequence sent is
    // its complement, bit 0 first; over a good frame and its FCS the
    // register ends at the fixed residue CRC_GOOD.

    localparam logic [31:0] CRC_POLY = 32'hEDB88320;   // reflected 04C11DB7
    localparam logic [31:0] CRC_GOOD = 32'hDEBB20E3;

    function automatic logic [31:0] crc_bit(input logic [31:0] c, input logic b);
        crc_bit = (c[0] ^ b) ? ((c >> 1) ^ CRC_POLY) : (c >> 1);
    endfunction

    function automatic logic [31:0] crc_byte(input logic [31:0] c, input logic [7:0] b);
        logic [31:0] r;
        r = c;
        for (int i = 0; i < 8; i++)
            r = crc_bit(r, b[i]);
        crc_byte = r;
    endfunction

    // The multicast hash: six bits of the CRC register after the address
    // bytes have gone through it. No document here says which six; these
    // are bits 7..2 of the register shifted the other way (the bit
    // reversal of this one), which is what QEMU's hw/net/i82596.c uses.
    // UNVERIFIED (doc/i82596.md).
    // the argument is bits 29:24 of the register
    function automatic logic [5:0] hash_index(input logic [5:0] c);
        hash_index = {c[0], c[1], c[2], c[3], c[4], c[5]};
    endfunction

    // ---- SCB fields (p. 32-33) ----------------------------------------

    localparam logic [2:0] CUS_IDLE = 3'd0, CUS_SUSP = 3'd1, CUS_ACTIVE = 3'd2;
    localparam logic [3:0] RUS_IDLE = 4'h0, RUS_SUSP = 4'h1, RUS_NORES = 4'h2,
                           RUS_READY = 4'h4, RUS_NORBD = 4'hA, RUS_NOMORE = 4'hC;

endpackage

`default_nettype wire
